/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026
 *
 * RkISP1 Auto Focus algorithm
 */

#pragma once

#include <array>
#include <chrono>
#include <stdint.h>

#include <linux/rkisp1-config.h>

#include <libcamera/controls.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::rkisp1::algorithms {

class Af : public Algorithm
{
public:
	Af();
	~Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context,
		      const IPACameraSensorInfo &configInfo) override;
	void queueRequest(IPAContext &context, uint32_t frame,
			  IPAFrameContext &frameContext,
			  const ControlList &controls) override;
	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     RkISP1Params *params) override;
	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const rkisp1_stat_buffer *stats,
		     ControlList &metadata) override;

private:
	void afReset(IPAContext &context);
	void afCoarseScan(IPAContext &context);
	void afFineScan(IPAContext &context);
	bool afScan(IPAContext &context, int32_t step, int32_t end);
	bool afIsOutOfFocus() const;
	unsigned int buildAfmWindows();

	struct rkisp1_cif_isp_window defaultWindow_;
	struct rkisp1_cif_isp_window window_;
	struct rkisp1_cif_isp_window userWindow_;

	/*
	 * Up to RKISP1_CIF_ISP_AFM_MAX_WINDOWS (3) AFM measurement windows derived
	 * from window_ by buildAfmWindows(). The ISP measures sharpness/luminance
	 * in each; process() takes the max normalised sharpness across them.
	 */
	std::array<struct rkisp1_cif_isp_window,
		   RKISP1_CIF_ISP_AFM_MAX_WINDOWS> afmWindows_;
	unsigned int numAfmWindows_;

	double currentSharpness_;
	double maxSharpness_;
	double convergedSharpness_;
	int32_t  currentPos_;
	int32_t  bestPos_;
	int32_t  coarseScanEnd_;
	int32_t  fineScanStart_;
	int32_t  fineScanEnd_;
	std::chrono::steady_clock::time_point lensSettleDeadline_;
	uint32_t outOfFocusFrames_;

	bool coarseComplete_;
	bool fineComplete_;

	controls::AfModeEnum afMode_;
	controls::AfMeteringEnum afMeteringMode_;

	/* Tuning parameters */
	uint32_t coarseStep_;
	uint32_t fineStep_;
	uint32_t fineRange_;
	double   maxChange_;
	uint32_t ispThreshold_;
	uint32_t ispVarShift_;
	double   minLuminance_;
	uint32_t lensSettleMs_;
	uint32_t initialSettleMs_;
	uint32_t numWindowsCfg_;	/* max AFM windows to use (1..3, tuning) */
};

} /* namespace ipa::rkisp1::algorithms */

} /* namespace libcamera */
