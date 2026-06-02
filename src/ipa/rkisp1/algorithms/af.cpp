/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026
 *
 * RkISP1 Auto Focus algorithm
 *
 * Contrast-detect AF using the ISP AFC block. The lens is swept from min to
 * max focus position in coarse steps, then fine-scanned around the sharpest
 * position. The metering ROI is split into up to RKISP1_CIF_ISP_AFM_MAX_WINDOWS
 * windows (buildAfmWindows()); process() uses the highest luminance-normalised
 * sharpness across them so a flat region cannot dilute a sharp subject.
 */

#include "af.hpp"

#include <algorithm>

#include <linux/v4l2-controls.h>

#include <libcamera/base/log.h>
#include <libcamera/base/span.h>
#include <libcamera/base/utils.h>

#include <libcamera/control_ids.h>
#include <libcamera/geometry.h>

#include "libcamera/internal/value_node.h"

namespace libcamera {

namespace ipa::rkisp1::algorithms {

LOG_DEFINE_CATEGORY(RkISP1Af)

static constexpr uint32_t kDefaultCoarseStep   = 40;
static constexpr uint32_t kDefaultFineStep     = 5;
static constexpr uint32_t kDefaultFineRange    = 5;
static constexpr double   kDefaultMaxChange    = 0.5;
static constexpr uint32_t kDefaultIspThreshold = 4;
static constexpr uint32_t kDefaultIspVarShift  = 0;
static constexpr double   kDefaultMinLuminance = 16.0;

/* Standard dw9714 / ak7375 VCM DAC range */
static constexpr int32_t kDefaultMinPos = 0;
static constexpr int32_t kDefaultMaxPos = 1023;

static constexpr uint32_t kDefaultLensSettleMs = 120;
static constexpr uint32_t kDefaultInitialSettleMs = 300;
static constexpr uint32_t kDefaultNumWindows = 3;

Af::Af()
	: currentSharpness_(0.0), maxSharpness_(0.0), convergedSharpness_(0.0),
	  currentPos_(0), bestPos_(0),
	  coarseScanEnd_(0), fineScanStart_(0), fineScanEnd_(0),
	  outOfFocusFrames_(0), coarseComplete_(false), fineComplete_(false),
	  afMode_(controls::AfModeContinuous),
	  afMeteringMode_(controls::AfMeteringAuto),
	  coarseStep_(kDefaultCoarseStep), fineStep_(kDefaultFineStep),
	  fineRange_(kDefaultFineRange), maxChange_(kDefaultMaxChange),
	  ispThreshold_(kDefaultIspThreshold), ispVarShift_(kDefaultIspVarShift),
	  minLuminance_(kDefaultMinLuminance),
	  lensSettleMs_(kDefaultLensSettleMs),
	  initialSettleMs_(kDefaultInitialSettleMs)
{
	defaultWindow_ = {};
	window_        = {};
	userWindow_    = {};
	afmWindows_    = {};
	numAfmWindows_ = 1;
	numWindowsCfg_ = kDefaultNumWindows;
}

int Af::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	coarseStep_    = tuningData["coarse-step"].get<uint32_t>().value_or(kDefaultCoarseStep);
	fineStep_      = tuningData["fine-step"].get<uint32_t>().value_or(kDefaultFineStep);
	fineRange_     = tuningData["fine-range"].get<uint32_t>().value_or(kDefaultFineRange);
	maxChange_     = tuningData["max-change"].get<double>().value_or(kDefaultMaxChange);
	ispThreshold_  = tuningData["isp-threshold"].get<uint32_t>().value_or(kDefaultIspThreshold);
	ispVarShift_   = tuningData["isp-var-shift"].get<uint32_t>().value_or(kDefaultIspVarShift);
	minLuminance_  = tuningData["min-luminance"].get<double>().value_or(kDefaultMinLuminance);
	lensSettleMs_  = tuningData["lens-settle-ms"].get<uint32_t>().value_or(kDefaultLensSettleMs);
	initialSettleMs_ = tuningData["initial-settle-ms"].get<uint32_t>().value_or(kDefaultInitialSettleMs);
	numWindowsCfg_ = std::clamp<uint32_t>(
		tuningData["afm-windows"].get<uint32_t>().value_or(kDefaultNumWindows),
		1, RKISP1_CIF_ISP_AFM_MAX_WINDOWS);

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

	/* Fall back to standard VCM DAC range if kernel reports nothing useful */
	if (context.configuration.lens.maxFocusPosition <=
	    context.configuration.lens.minFocusPosition) {
		LOG(RkISP1Af, Warning)
			<< "Invalid lens range from kernel, defaulting to "
			<< kDefaultMinPos << "-" << kDefaultMaxPos;
		context.configuration.lens.minFocusPosition = kDefaultMinPos;
		context.configuration.lens.maxFocusPosition = kDefaultMaxPos;
	}

	uint32_t w = configInfo.outputSize.width;
	uint32_t h = configInfo.outputSize.height;

	defaultWindow_.h_offs = utils::alignDown(w / 4, 2);
	defaultWindow_.v_offs = utils::alignDown(h / 4, 2);
	defaultWindow_.h_size = utils::alignDown(w / 2, 2);
	defaultWindow_.v_size = utils::alignDown(h / 2, 2);

	window_     = defaultWindow_;
	userWindow_ = defaultWindow_;
	afMeteringMode_ = controls::AfMeteringAuto;

	LOG(RkISP1Af, Debug)
		<< "AFC window: (" << window_.h_offs << "," << window_.v_offs
		<< ") " << window_.h_size << "x" << window_.v_size;

	const auto &lens = context.configuration.lens;

	LOG(RkISP1Af, Info)
		<< "Lens range: " << lens.minFocusPosition
		<< " - " << lens.maxFocusPosition
		<< "  coarseStep=" << coarseStep_
		<< "  fineStep=" << fineStep_
		<< "  fineRange=" << fineRange_ << "%"
		<< "  lensSettleMs=" << lensSettleMs_
		<< "  initialSettleMs=" << initialSettleMs_;

	context.ctrlMap[&controls::AfMode] =
		ControlInfo(controls::AfModeValues);
	context.ctrlMap[&controls::AfTrigger] =
		ControlInfo(controls::AfTriggerValues);
	context.ctrlMap[&controls::AfState] =
		ControlInfo(controls::AfStateValues);
	context.ctrlMap[&controls::AfMetering] =
		ControlInfo(controls::AfMeteringValues);
	context.ctrlMap[&controls::AfWindows] =
		ControlInfo(Rectangle{},
			    Rectangle(0, 0, w, h),
			    Rectangle{});
	context.ctrlMap[&controls::LensPosition] = ControlInfo(
		static_cast<float>(lens.minFocusPosition),
		static_cast<float>(lens.maxFocusPosition),
		static_cast<float>(lens.minFocusPosition));
	context.ctrlMap[&controls::FocusFoM] =
		ControlInfo(0, static_cast<int32_t>(UINT16_MAX));

	afMode_ = controls::AfModeContinuous;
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

	const auto &lens = context.configuration.lens;

	/* Handle mode change first */
	const auto &afMode = controls.get(controls::AfMode);
	if (afMode) {
		controls::AfModeEnum newMode =
			static_cast<controls::AfModeEnum>(*afMode);
		if (newMode != afMode_) {
			afMode_ = newMode;
			if (afMode_ == controls::AfModeContinuous)
				afReset(context);
		}
	}

	/* Handle trigger */
	const auto &afTrigger = controls.get(controls::AfTrigger);
	if (afTrigger) {
		if (*afTrigger == controls::AfTriggerStart) {
			if (afMode_ == controls::AfModeAuto ||
			    afMode_ == controls::AfModeContinuous)
				afReset(context);
		} else if (*afTrigger == controls::AfTriggerCancel) {
			/* Park at best position found so far */
			fineComplete_ = true;
			coarseComplete_ = true;
			context.activeState.af.lensPosition   = bestPos_;
			context.activeState.af.applyLensCtrls = true;
		}
	}

	/* Manual lens position override. Manual mode cancels any scan in progress. */
	if (afMode_ == controls::AfModeManual) {
		coarseComplete_ = true;
		fineComplete_ = true;
		const auto &lensPos = controls.get(controls::LensPosition);
		if (lensPos) {
			context.activeState.af.lensPosition = std::clamp(
				static_cast<int32_t>(*lensPos),
				lens.minFocusPosition,
				lens.maxFocusPosition);
			context.activeState.af.applyLensCtrls = true;
		}
	}

	/* Update metering mode — applies to next frame */
	const auto &afMetering = controls.get(controls::AfMetering);
	if (afMetering) {
		afMeteringMode_ = static_cast<controls::AfMeteringEnum>(*afMetering);
		if (afMeteringMode_ == controls::AfMeteringAuto)
			window_ = defaultWindow_;
		else if (afMeteringMode_ == controls::AfMeteringWindows &&
			 userWindow_.h_size > 0 && userWindow_.v_size > 0)
			window_ = userWindow_;
	}

	/* Update AF window — takes effect next prepare() */
	const auto &afWindows = controls.get(controls::AfWindows);
	if (afWindows && !afWindows->empty()) {
		const Rectangle &r = (*afWindows)[0];
		if (r.width > 0 && r.height > 0) {
			uint32_t frameWidth = defaultWindow_.h_offs * 2 +
				defaultWindow_.h_size;
			uint32_t frameHeight = defaultWindow_.v_offs * 2 +
				defaultWindow_.v_size;
			int x = std::clamp(r.x, 0, static_cast<int>(frameWidth));
			int y = std::clamp(r.y, 0, static_cast<int>(frameHeight));
			uint32_t maxWidth = frameWidth - x;
			uint32_t maxHeight = frameHeight - y;

			userWindow_.h_offs =
				utils::alignDown(static_cast<uint32_t>(x), 2);
			userWindow_.v_offs =
				utils::alignDown(static_cast<uint32_t>(y), 2);
			userWindow_.h_size =
				utils::alignDown(std::min(r.width, maxWidth), 2);
			userWindow_.v_size =
				utils::alignDown(std::min(r.height, maxHeight), 2);

			if (userWindow_.h_size > 0 && userWindow_.v_size > 0 &&
			    afMeteringMode_ == controls::AfMeteringWindows)
				window_ = userWindow_;
		}
	}
}

unsigned int Af::buildAfmWindows()
{
	/*
	 * Split the metering ROI along its longer axis. The 3-window layout
	 * uses an outer/centre/outer (1/4, 1/2, 1/4) split so a centred subject
	 * gets the largest window; fall back to two halves or one window when
	 * the ROI is too small to keep each window above kMinSide.
	 */
	constexpr uint32_t kMinSide = 32;

	afmWindows_[0] = window_;
	for (unsigned int i = 1; i < afmWindows_.size(); i++)
		afmWindows_[i] = {};

	bool splitVertically = window_.v_size >= window_.h_size;
	uint32_t extent = splitVertically ? window_.v_size : window_.h_size;
	uint32_t base   = splitVertically ? window_.v_offs : window_.h_offs;

	auto place = [&](unsigned int i, uint32_t offs, uint32_t size) {
		struct rkisp1_cif_isp_window w = window_;
		if (splitVertically) {
			w.v_offs = base + offs;
			w.v_size = size;
		} else {
			w.h_offs = base + offs;
			w.h_size = size;
		}
		afmWindows_[i] = w;
	};

	/* Centre-weighted 3-window layout (needs each outer window >= kMinSide). */
	if (numWindowsCfg_ >= 3 && (extent / 4) >= kMinSide) {
		uint32_t outer  = utils::alignDown(extent / 4, 2);
		uint32_t centre = utils::alignDown(extent - 2 * outer, 2);
		place(0, 0, outer);
		place(1, outer, centre);
		place(2, outer + centre, outer);
		return 3;
	}

	/* Two equal halves. */
	if (numWindowsCfg_ >= 2 && (extent / 2) >= kMinSide) {
		uint32_t half = utils::alignDown(extent / 2, 2);
		place(0, 0, half);
		place(1, half, half);
		return 2;
	}

	return 1;
}

void Af::prepare([[maybe_unused]] IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 RkISP1Params *params)
{
	numAfmWindows_ = buildAfmWindows();

	auto afcConfig = params->block<BlockType::Afc>();
	afcConfig.setEnabled(true);
	afcConfig->num_afm_win = numAfmWindows_;
	for (unsigned int i = 0; i < numAfmWindows_; i++)
		afcConfig->afm_win[i] = afmWindows_[i];
	afcConfig->thres       = ispThreshold_;
	afcConfig->var_shift   = ispVarShift_;
}

void Af::process(IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const rkisp1_stat_buffer *stats,
		 ControlList &metadata)
{
	if (disabled_ || !stats)
		return;

	if (!(stats->meas_type & RKISP1_CIF_ISP_STAT_AFM))
		return;

	/*
	 * Luminance-normalised sharpness (sum / lum²), max across the AFM
	 * windows. Disabled windows report a zero sum and never win, so this
	 * holds even if num_afm_win changed since the stats were measured.
	 * rawSum/rawLum hold the winning window's values for the debug log.
	 */
	uint32_t rawSum = 0, rawLum = 0;
	currentSharpness_ = 0.0;
	for (unsigned int i = 0; i < RKISP1_CIF_ISP_AFM_MAX_WINDOWS; i++) {
		uint32_t s = stats->params.af.window[i].sum;
		uint32_t l = stats->params.af.window[i].lum;
		double lum = std::max(static_cast<double>(l), minLuminance_);
		double sharpness = static_cast<double>(s) / (lum * lum);
		if (sharpness > currentSharpness_) {
			currentSharpness_ = sharpness;
			rawSum = s;
			rawLum = l;
		}
	}

	if (afMode_ != controls::AfModeManual) {
		if (!fineComplete_) {
			afCoarseScan(context);
			afFineScan(context);
		} else {
			if (afIsOutOfFocus()) {
				if (++outOfFocusFrames_ >= 3) {
					if (afMode_ == controls::AfModeContinuous)
						afReset(context);
				}
			} else {
				outOfFocusFrames_ = 0;
				convergedSharpness_ =
					(convergedSharpness_ * 7 + currentSharpness_) / 8;
			}
		}
	}

	/* Report AfState */
	controls::AfStateEnum afState;
	if (afMode_ == controls::AfModeManual) {
		afState = controls::AfStateIdle;
	} else if (fineComplete_) {
		afState = controls::AfStateFocused;
	} else {
		afState = controls::AfStateScanning;
	}
	metadata.set(controls::AfState, static_cast<int32_t>(afState));

	/* Echo metering mode */
	metadata.set(controls::AfMetering, static_cast<int32_t>(afMeteringMode_));

	/* Report current lens position */
	metadata.set(controls::LensPosition,
		     static_cast<float>(context.activeState.af.lensPosition));

	/* Report luminance-normalised sharpness figure of merit (0-65535) */
	if (maxSharpness_ > 0.0) {
		uint32_t fom = static_cast<uint32_t>(
			std::min(currentSharpness_ / maxSharpness_ * UINT16_MAX,
				 static_cast<double>(UINT16_MAX)));
		metadata.set(controls::FocusFoM, static_cast<int32_t>(fom));
	}

	LOG(RkISP1Af, Debug)
		<< "sharpness=" << rawSum
		<< "  luminance=" << rawLum
		<< "  normalized=" << currentSharpness_
		<< "  windows=" << numAfmWindows_
		<< "  lens=" << context.activeState.af.lensPosition
		<< "  state=" << static_cast<int32_t>(afState);
}

void Af::afReset(IPAContext &context)
{
	const auto &lens = context.configuration.lens;

	maxSharpness_       = 0.0;
	convergedSharpness_ = 0.0;
	outOfFocusFrames_   = 0;
	currentPos_         = lens.minFocusPosition;
	bestPos_            = lens.minFocusPosition;
	coarseScanEnd_      = lens.maxFocusPosition;
	fineScanStart_      = lens.minFocusPosition;
	fineScanEnd_        = lens.maxFocusPosition;
	coarseComplete_     = false;
	fineComplete_       = false;
	lensSettleDeadline_ = std::chrono::steady_clock::now() +
		std::chrono::milliseconds(initialSettleMs_);
	context.activeState.af.lensPosition = currentPos_;
	context.activeState.af.applyLensCtrls = true;
}

void Af::afCoarseScan(IPAContext &context)
{
	if (coarseComplete_)
		return;

	if (std::chrono::steady_clock::now() < lensSettleDeadline_)
		return;

	if (afScan(context, static_cast<int32_t>(coarseStep_), coarseScanEnd_)) {
		coarseComplete_ = true;
		maxSharpness_   = 0.0;

		const auto &lens = context.configuration.lens;
		int32_t totalRange = lens.maxFocusPosition - lens.minFocusPosition;
		int32_t halfFine = static_cast<int32_t>(totalRange * fineRange_ / 100);

		fineScanStart_ = std::max(lens.minFocusPosition, bestPos_ - halfFine);
		fineScanEnd_   = std::min(lens.maxFocusPosition, bestPos_ + halfFine);

		currentPos_  = fineScanStart_;
		lensSettleDeadline_ = std::chrono::steady_clock::now() +
			std::chrono::milliseconds(lensSettleMs_);

		context.activeState.af.lensPosition   = currentPos_;
		context.activeState.af.applyLensCtrls = true;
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
			<< " (normalized sharpness=" << maxSharpness_ << ")";
	}
}

bool Af::afScan(IPAContext &context, int32_t step, int32_t end)
{
	if (currentPos_ > end) {
		/* Scan finished: park the lens at the global-best position. */
		context.activeState.af.lensPosition   = bestPos_;
		context.activeState.af.applyLensCtrls = true;
		lensSettleDeadline_ = std::chrono::steady_clock::now() +
			std::chrono::milliseconds(lensSettleMs_);
		return true;
	}

	/*
	 * Sample every position up to `end` and keep the global maximum rather
	 * than stopping at the first downward step. The AFC statistic is noisy
	 * and non-monotonic at low contrast, where a greedy hill-climb converges
	 * early on a local dip instead of the true peak.
	 */
	if (currentSharpness_ > maxSharpness_) {
		maxSharpness_ = currentSharpness_;
		bestPos_      = currentPos_;
	}

	currentPos_ = std::min(currentPos_ + step, end + 1);
	context.activeState.af.lensPosition   = std::min(currentPos_, end);
	context.activeState.af.applyLensCtrls = true;
	lensSettleDeadline_ = std::chrono::steady_clock::now() +
		std::chrono::milliseconds(lensSettleMs_);

	return false;
}

bool Af::afIsOutOfFocus() const
{
	if (convergedSharpness_ == 0.0)
		return false;

	if (currentSharpness_ >= convergedSharpness_)
		return false;

	double ratio = (convergedSharpness_ - currentSharpness_) /
		       convergedSharpness_;

	return ratio > maxChange_;
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::rkisp1::algorithms */

} /* namespace libcamera */
