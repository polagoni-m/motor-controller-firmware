/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include "motorctl/drv8871.h"

void mc_drv8871_map(enum mc_bridge_mode mode, float duty, enum mc_decay decay,
		    struct mc_bridge_out *out)
{
	if (duty > 1.0f) {
		duty = 1.0f;
	} else if (duty < -1.0f) {
		duty = -1.0f;
	} else if (duty != duty) { /* NaN -> safe */
		mode = MC_BRIDGE_COAST;
	}

	switch (mode) {
	case MC_BRIDGE_BRAKE:
		out->in1 = 1.0f;
		out->in2 = 1.0f;
		return;
	case MC_BRIDGE_DRIVE:
		break;
	case MC_BRIDGE_COAST:
	default:
		out->in1 = 0.0f;
		out->in2 = 0.0f;
		return;
	}

	if (decay == MC_DECAY_FAST) {
		if (duty >= 0.0f) {
			out->in1 = duty;
			out->in2 = 0.0f;
		} else {
			out->in1 = 0.0f;
			out->in2 = -duty;
		}
	} else {
		if (duty >= 0.0f) {
			out->in1 = 1.0f;
			out->in2 = 1.0f - duty;
		} else {
			out->in1 = 1.0f + duty;
			out->in2 = 1.0f;
		}
	}
}

float mc_drv8871_avg_voltage_frac(const struct mc_bridge_out *out)
{
	/* Edge-aligned: forward for max(0, d1 - d2), reverse for
	 * max(0, d2 - d1); both-high (brake) contributes 0 V.
	 */
	return out->in1 - out->in2;
}
