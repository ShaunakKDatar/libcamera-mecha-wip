/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2026, Shaunak Datar
 *
 * RkISP1 Auto Focus algorithm
 */

#pragma once

#include <chrono>
#include <stdint.h>

#include <linux/rkisp1-config.h>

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
	bool afIsOutOfFocus(const IPAContext &context) const; /* context reserved for future ROI */

	struct rkisp1_cif_isp_window window_;

	uint32_t currentSharpness_;
	uint32_t maxSharpness_;
	uint32_t convergedSharpness_;
	int32_t  currentPos_;
	int32_t  bestPos_;
	int32_t  coarseScanEnd_;
	int32_t  fineScanStart_;
	int32_t  fineScanEnd_;
	std::chrono::steady_clock::time_point lensSettleDeadline_;
	uint32_t outOfFocusFrames_;

	bool coarseComplete_;
	bool fineComplete_;

	/* Tuning parameters */
	uint32_t coarseStep_;
	uint32_t fineStep_;
	uint32_t fineRange_;
	double   maxChange_;
	uint32_t ispThreshold_;
	uint32_t ispVarShift_;
};

} /* namespace ipa::rkisp1::algorithms */

} /* namespace libcamera */
