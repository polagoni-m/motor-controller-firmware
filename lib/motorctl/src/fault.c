/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include "motorctl/fault.h"

void mc_fault_init(struct mc_fault_mgr *fm, const struct mc_fault_cfg *cfg)
{
	fm->cfg = *cfg;
	fm->latched = 0U;
	fm->oc_count = 0U;
	fm->stall_timing = false;
	fm->stall_since = 0U;
	fm->uv_timing = false;
	fm->uv_since = 0U;
	fm->ov_timing = false;
	fm->ov_since = 0U;
	fm->last_cmd_us = 0U;
	fm->trip_count = 0U;
}

void mc_fault_cmd_received(struct mc_fault_mgr *fm, uint32_t now_us)
{
	fm->last_cmd_us = now_us;
}

static void latch(struct mc_fault_mgr *fm, uint32_t bits)
{
	if ((fm->latched & bits) != bits) {
		fm->trip_count++;
	}
	fm->latched |= bits;
}

void mc_fault_set(struct mc_fault_mgr *fm, uint32_t bits)
{
	latch(fm, bits);
}

/* Persistence timer: true once cond has held for at least t_us. */
static bool persist(bool cond, bool *timing, uint32_t *since, uint32_t now, uint32_t t_us)
{
	if (!cond) {
		*timing = false;
		return false;
	}
	if (!*timing) {
		*timing = true;
		*since = now;
	}
	return (uint32_t)(now - *since) >= t_us;
}

uint32_t mc_fault_update(struct mc_fault_mgr *fm, const struct mc_fault_in *in)
{
	const struct mc_fault_cfg *c = &fm->cfg;

	/* Over-current: N consecutive samples above the software limit. */
	if (fabsf(in->i_arm) > c->oc_limit_a) {
		if (fm->oc_count < UINT16_MAX) {
			fm->oc_count++;
		}
	} else {
		fm->oc_count = 0U;
	}
	if (fm->oc_count >= c->oc_samples) {
		latch(fm, MC_FAULT_OVERCURRENT);
	}

	/* Stall: high current but (almost) no motion while driving. */
	const bool stall_cond = in->driving && fabsf(in->i_arm) > c->stall_current_a &&
				fabsf(in->omega) < c->stall_speed;

	if (persist(stall_cond, &fm->stall_timing, &fm->stall_since, in->now_us,
		    c->stall_time_us)) {
		latch(fm, MC_FAULT_STALL);
	}

	/* Supply window. */
	if (persist(in->vm < c->uv_v, &fm->uv_timing, &fm->uv_since, in->now_us,
		    c->volt_time_us)) {
		latch(fm, MC_FAULT_UNDERVOLTAGE);
	}
	if (persist(in->vm > c->ov_v, &fm->ov_timing, &fm->ov_since, in->now_us,
		    c->volt_time_us)) {
		latch(fm, MC_FAULT_OVERVOLTAGE);
	}

	/* Command watchdog. */
	if (in->timeout_armed && (uint32_t)(in->now_us - fm->last_cmd_us) > c->cmd_timeout_us) {
		latch(fm, MC_FAULT_CMD_TIMEOUT);
	}

	return fm->latched;
}

uint32_t mc_fault_clear(struct mc_fault_mgr *fm, const struct mc_fault_in *in)
{
	const struct mc_fault_cfg *c = &fm->cfg;
	uint32_t keep = 0U;

	if ((fm->latched & MC_FAULT_OVERCURRENT) && fabsf(in->i_arm) > c->oc_limit_a) {
		keep |= MC_FAULT_OVERCURRENT;
	}
	if ((fm->latched & MC_FAULT_UNDERVOLTAGE) && in->vm < c->uv_v + c->volt_hyst_v) {
		keep |= MC_FAULT_UNDERVOLTAGE;
	}
	if ((fm->latched & MC_FAULT_OVERVOLTAGE) && in->vm > c->ov_v - c->volt_hyst_v) {
		keep |= MC_FAULT_OVERVOLTAGE;
	}
	/* Sensor calibration faults need a successful re-calibration. */
	keep |= fm->latched & MC_FAULT_SENSOR;

	fm->latched = keep;
	fm->oc_count = 0U;
	fm->stall_timing = false;
	fm->uv_timing = false;
	fm->ov_timing = false;
	fm->last_cmd_us = in->now_us;
	return keep;
}

const char *mc_fault_name(uint32_t bits)
{
	if (bits & MC_FAULT_OVERCURRENT) {
		return "OVERCURRENT";
	}
	if (bits & MC_FAULT_STALL) {
		return "STALL";
	}
	if (bits & MC_FAULT_UNDERVOLTAGE) {
		return "UNDERVOLTAGE";
	}
	if (bits & MC_FAULT_OVERVOLTAGE) {
		return "OVERVOLTAGE";
	}
	if (bits & MC_FAULT_CMD_TIMEOUT) {
		return "CMD_TIMEOUT";
	}
	if (bits & MC_FAULT_SENSOR) {
		return "SENSOR";
	}
	return "NONE";
}
