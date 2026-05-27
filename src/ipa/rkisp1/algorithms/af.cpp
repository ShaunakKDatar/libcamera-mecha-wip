/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Shaunak Datar
 *
 * RkISP1 Auto Focus algorithm
 *
 * Contrast-based hill-climbing CDAF using the ISP AFC measurement block.
 * The ISP measures sharpness (sum of absolute gradients) in up to 3 windows;
 * we configure one centered window and sweep the VCM lens position from min
 * to max in coarse steps, then fine-scan around the sharpest position.
 */

#include "af.hpp"

#include <algorithm>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::rkisp1::algorithms {

LOG_DEFINE_CATEGORY(RkISP1Af)

static constexpr uint32_t kDefaultCoarseStep   = 50;
static constexpr uint32_t kDefaultFineStep     = 5;
static constexpr uint32_t kDefaultFineRange    = 7;    /* ±5% of total range */
static constexpr double   kDefaultMaxChange    = 0.5;
static constexpr uint32_t kDefaultIspThreshold = 4;
static constexpr uint32_t kDefaultIspVarShift  = 0;

/* Time to wait after a lens move for VCM to settle and ISP stats to update. */
static constexpr auto kVcmSettleTime    = std::chrono::milliseconds(200);
/* Extra settle time at scan start to let AGC stabilise before sampling. */
static constexpr auto kInitialSettleTime = std::chrono::milliseconds(1000);

Af::Af()
	: currentSharpness_(0), maxSharpness_(0), convergedSharpness_(0),
	  currentPos_(0), bestPos_(0),
	  coarseScanEnd_(0), fineScanStart_(0), fineScanEnd_(0),
	  outOfFocusFrames_(0), coarseComplete_(false), fineComplete_(false),
	  coarseStep_(kDefaultCoarseStep), fineStep_(kDefaultFineStep),
	  fineRange_(kDefaultFineRange), maxChange_(kDefaultMaxChange),
	  ispThreshold_(kDefaultIspThreshold), ispVarShift_(kDefaultIspVarShift)
{
	window_ = {};
}

int Af::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	coarseStep_   = tuningData["coarse-step"].get<uint32_t>().value_or(kDefaultCoarseStep);
	fineStep_     = tuningData["fine-step"].get<uint32_t>().value_or(kDefaultFineStep);
	fineRange_    = tuningData["fine-range"].get<uint32_t>().value_or(kDefaultFineRange);
	maxChange_    = tuningData["max-change"].get<double>().value_or(kDefaultMaxChange);
	ispThreshold_ = tuningData["isp-threshold"].get<uint32_t>().value_or(kDefaultIspThreshold);
	ispVarShift_  = tuningData["isp-var-shift"].get<uint32_t>().value_or(kDefaultIspVarShift);

	return 0;
}

int Af::configure(IPAContext &context, const IPACameraSensorInfo &configInfo)
{
	if (!context.configuration.lens.present) {
		LOG(RkISP1Af, Debug) << "No lens present, AF disabled";
		disabled_ = true;
		return 0;
	}

	disabled_ = false;

	/* Center a window covering ~50% of the active area. */
	uint32_t w = configInfo.outputSize.width;
	uint32_t h = configInfo.outputSize.height;

	window_.h_offs = utils::alignDown(w / 4, 2);
	window_.v_offs = utils::alignDown(h / 4, 2);
	window_.h_size = utils::alignDown(w / 2, 2);
	window_.v_size = utils::alignDown(h / 2, 2);

	LOG(RkISP1Af, Debug)
		<< "AFC window: (" << window_.h_offs << "," << window_.v_offs
		<< ") " << window_.h_size << "x" << window_.v_size;

	/* Add AF controls to the control map. */
	const auto &lens = context.configuration.lens;
	context.ctrlMap[&controls::AfMode] = ControlInfo(controls::AfModeValues);
	context.ctrlMap[&controls::AfWindows] =
		ControlInfo(Rectangle{}, Rectangle{ 0, 0, w, h }, Rectangle{});
	context.ctrlMap[&controls::LensPosition] = ControlInfo(
		static_cast<float>(lens.minFocusPosition),
		static_cast<float>(lens.maxFocusPosition),
		static_cast<float>(lens.minFocusPosition));

	afReset(context);
	return 0;
}

void Af::queueRequest(IPAContext &context,
		      [[maybe_unused]] uint32_t frame,
		      [[maybe_unused]] IPAFrameContext &frameContext,
		      const ControlList &controls)
{
	if (!context.configuration.lens.present)
		return;

	const auto &afWindows = controls.get(controls::AfWindows);
	if (afWindows && !afWindows->empty()) {
		const auto &r = (*afWindows)[0];
		bool windowChanged = (window_.h_offs != (uint32_t)r.x ||
				      window_.v_offs != (uint32_t)r.y ||
				      window_.h_size != (uint32_t)r.width ||
				      window_.v_size != (uint32_t)r.height);
		window_.h_offs = r.x;
		window_.v_offs = r.y;
		window_.h_size = r.width;
		window_.v_size = r.height;

		if (windowChanged) {
			LOG(RkISP1Af, Debug)
				<< "AF window updated to (" << r.x << "," << r.y
				<< ") " << r.width << "x" << r.height;
			/*
			 * Window changed: invalidate the converged reference so the
			 * out-of-focus detector immediately triggers a new scan.
			 * If a scan is already in progress, leave it running — it
			 * will naturally pick up the new window on the next frame.
			 */
			convergedSharpness_ = 0;
			outOfFocusFrames_   = 0;
		}
	}

	const auto &afMode = controls.get(controls::AfMode);
	if (afMode) {
		if (*afMode == controls::AfModeManual) {
			/* Manual mode: use LensPosition if provided. */
			const auto &lensPos = controls.get(controls::LensPosition);
			if (lensPos) {
				context.activeState.af.lensPosition =
					static_cast<int32_t>(*lensPos);
				context.activeState.af.applyLensCtrls = true;
				LOG(RkISP1Af, Debug)
					<< "Manual lens position: "
					<< context.activeState.af.lensPosition;
			}
		} else if (*afMode == controls::AfModeContinuous) {
			/* Restart scan when switching to continuous. */
			// afReset(context);
		}
	}
}

void Af::prepare([[maybe_unused]] IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 RkISP1Params *params)
{
	auto afcConfig = params->block<BlockType::Afc>();
	afcConfig.setEnabled(true);
	afcConfig->num_afm_win = 1;
	afcConfig->afm_win[0]  = window_;
	afcConfig->thres       = ispThreshold_;
	afcConfig->var_shift   = ispVarShift_;
}

void Af::process(IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const rkisp1_stat_buffer *stats,
		 [[maybe_unused]] ControlList &metadata)
{
	if (!stats)
		return;

	if (!(stats->meas_type & RKISP1_CIF_ISP_STAT_AFM))
		return;

	currentSharpness_ = stats->params.af.window[0].sum;

	LOG(RkISP1Af, Debug)
		<< "AF sharpness=" << currentSharpness_
		<< " pos=" << context.activeState.af.lensPosition
		<< " state=" << (coarseComplete_ ? (fineComplete_ ? "stable" : "fine") : "coarse");

	if (!fineComplete_) {
		afCoarseScan(context);
		afFineScan(context);
	} else {
		if (afIsOutOfFocus(context)) {
			if (++outOfFocusFrames_ >= 3)
				afReset(context);
		} else {
			outOfFocusFrames_ = 0;
			/* Slowly track ambient sharpness with EMA (alpha=0.125). */
			convergedSharpness_ = (convergedSharpness_ * 7 + currentSharpness_) / 8;
		}
	}
}

void Af::afReset(IPAContext &context)
{
	const auto &lens = context.configuration.lens;

	maxSharpness_       = 0;
	convergedSharpness_ = 0;
	outOfFocusFrames_   = 0;
	currentPos_         = lens.minFocusPosition;
	bestPos_            = lens.minFocusPosition;
	coarseScanEnd_      = lens.maxFocusPosition;
	fineScanStart_      = lens.minFocusPosition;
	fineScanEnd_        = lens.maxFocusPosition;
	coarseComplete_     = false;
	fineComplete_       = false;
	/*
	 * Don't move the lens immediately — let it stay at its current hardware
	 * position while AGC stabilises. The scan will begin once the deadline
	 * passes and move to minFocusPosition on the first scan step.
	 */
	lensSettleDeadline_ = std::chrono::steady_clock::now() + kInitialSettleTime;
	context.activeState.af.applyLensCtrls = false;

	LOG(RkISP1Af, Debug) << "AF reset, scanning ["
			     << lens.minFocusPosition << ", "
			     << lens.maxFocusPosition << "]";
}

void Af::afCoarseScan(IPAContext &context)
{
	if (coarseComplete_)
		return;

	if (std::chrono::steady_clock::now() < lensSettleDeadline_)
		return;

	if (afScan(context, static_cast<int32_t>(coarseStep_), coarseScanEnd_)) {
		coarseComplete_ = true;
		maxSharpness_   = 0;

		/* Set fine scan range around coarse peak. */
		const auto &lens = context.configuration.lens;
		int32_t totalRange = lens.maxFocusPosition - lens.minFocusPosition;
		int32_t halfFine = static_cast<int32_t>(totalRange * fineRange_ / 100);

		fineScanStart_ = std::max(lens.minFocusPosition, bestPos_ - halfFine);
		fineScanEnd_   = std::min(lens.maxFocusPosition, bestPos_ + halfFine);

		currentPos_  = fineScanStart_;
		lensSettleDeadline_ = std::chrono::steady_clock::now() + kVcmSettleTime;

		context.activeState.af.lensPosition  = currentPos_;
		context.activeState.af.applyLensCtrls = true;

		LOG(RkISP1Af, Debug)
			<< "Coarse done, bestPos=" << bestPos_
			<< " fine range [" << fineScanStart_
			<< ", " << fineScanEnd_ << "]";
	}
}

void Af::afFineScan(IPAContext &context)
{
	if (!coarseComplete_ || fineComplete_)
		return;

	if (std::chrono::steady_clock::now() < lensSettleDeadline_)
		return;

	if (afScan(context, static_cast<int32_t>(fineStep_), fineScanEnd_)) {
		fineComplete_       = true;
		convergedSharpness_ = currentSharpness_;
		outOfFocusFrames_   = 0;
		LOG(RkISP1Af, Info)
			<< "AF converged at lens position " << bestPos_
			<< " (sharpness=" << maxSharpness_ << ")";
	}
}

bool Af::afScan(IPAContext &context, int32_t step, int32_t end)
{
	if (currentPos_ > end) {
		/* Reached scan limit — settle at best position. */
		context.activeState.af.lensPosition  = bestPos_;
		context.activeState.af.applyLensCtrls = true;
		lensSettleDeadline_ = std::chrono::steady_clock::now() + kVcmSettleTime;
		return true;
	}

	/*
	 * Hill-climbing: keep advancing while sharpness is still increasing
	 * (with 10% hysteresis to tolerate noise). A significant drop means
	 * we have passed the peak.
	 */
	if ((uint64_t)currentSharpness_ * 10 >= (uint64_t)maxSharpness_ * 9) {
		/* Positive or flat derivative — update best and keep going. */
		if (currentSharpness_ > maxSharpness_) {
			maxSharpness_ = currentSharpness_;
			bestPos_      = currentPos_;
		}
		currentPos_ += step;
		context.activeState.af.lensPosition  = currentPos_;
		context.activeState.af.applyLensCtrls = true;
		lensSettleDeadline_ = std::chrono::steady_clock::now() + kVcmSettleTime;
	} else {
		/* Negative derivative — we passed the peak. */
		context.activeState.af.lensPosition  = bestPos_;
		context.activeState.af.applyLensCtrls = true;
		lensSettleDeadline_ = std::chrono::steady_clock::now() + kVcmSettleTime;
		return true;
	}

	return false;
}

bool Af::afIsOutOfFocus([[maybe_unused]] const IPAContext &context) const
{
	if (convergedSharpness_ == 0)
		return false;

	if (currentSharpness_ >= convergedSharpness_)
		return false;

	double ratio = static_cast<double>(convergedSharpness_ - currentSharpness_) /
		       convergedSharpness_;

	LOG(RkISP1Af, Debug) << "Focus stability ratio: " << ratio;

	return ratio > maxChange_;
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::rkisp1::algorithms */

} /* namespace libcamera */
