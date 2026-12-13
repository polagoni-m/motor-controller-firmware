/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>
#include <zephyr/ztest.h>

#include "motorctl/fault.h"

static const struct mc_fault_cfg fcfg = {
	.oc_limit_a = 1.8f,
	.oc_samples = 5U,
	.stall_current_a = 1.0f,
	.stall_speed = 15.0f,
	.stall_time_us = 500000U,
	.uv_v = 9.0f,
	.ov_v = 15.0f,
	.volt_hyst_v = 0.5f,
	.volt_time_us = 5000U,
	.cmd_timeout_us = 200000U,
};

static struct mc_fault_mgr fm;

static struct mc_fault_in nominal(uint32_t t)
{
	return (struct mc_fault_in){
		.now_us = t, .i_arm = 0.5f, .vm = 12.0f, .omega = 300.0f,
		.driving = true, .timeout_armed = false,
	};
}

static void before(void *f)
{
	ARG_UNUSED(f);
	mc_fault_init(&fm, &fcfg);
}

ZTEST(fault, test_healthy)
{
	for (uint32_t t = 0; t < 1000000U; t += 100U) {
		struct mc_fault_in in = nominal(t);

		zassert_equal(mc_fault_update(&fm, &in), 0U);
	}
	zassert_equal(fm.trip_count, 0U);
}

ZTEST(fault, test_overcurrent_needs_consecutive_samples)
{
	struct mc_fault_in in = nominal(0U);

	in.i_arm = -2.0f; /* sign does not matter */
	for (int k = 0; k < 4; k++) {
		zassert_equal(mc_fault_update(&fm, &in), 0U, "k=%d", k);
	}
	in.i_arm = 1.0f; /* one good sample resets the count */
	zassert_equal(mc_fault_update(&fm, &in), 0U);
	in.i_arm = 2.0f;
	for (int k = 0; k < 4; k++) {
		zassert_equal(mc_fault_update(&fm, &in), 0U);
	}
	zassert_equal(mc_fault_update(&fm, &in), MC_FAULT_OVERCURRENT);
	zassert_equal(fm.trip_count, 1U);

	/* latched even after the current drops */
	in.i_arm = 0.0f;
	zassert_equal(mc_fault_update(&fm, &in), MC_FAULT_OVERCURRENT);
	zassert_equal(mc_fault_clear(&fm, &in), 0U);
	zassert_equal(mc_fault_update(&fm, &in), 0U);
}

ZTEST(fault, test_stall)
{
	struct mc_fault_in in = nominal(0U);

	in.i_arm = 1.4f;
	in.omega = 2.0f;
	for (uint32_t t = 0; t < 499000U; t += 1000U) {
		in.now_us = t;
		zassert_equal(mc_fault_update(&fm, &in), 0U);
	}
	/* motion restarts the timer */
	in.omega = 100.0f;
	in.now_us = 499500U;
	zassert_equal(mc_fault_update(&fm, &in), 0U);
	in.omega = 2.0f;
	in.now_us = 500000U;
	zassert_equal(mc_fault_update(&fm, &in), 0U);
	in.now_us = 999000U;
	zassert_equal(mc_fault_update(&fm, &in), 0U);
	in.now_us = 1000000U;
	zassert_equal(mc_fault_update(&fm, &in), MC_FAULT_STALL);

	/* not driving -> no stall detection */
	mc_fault_init(&fm, &fcfg);
	in.driving = false;
	for (uint32_t t = 0; t < 2000000U; t += 1000U) {
		in.now_us = t;
		zassert_equal(mc_fault_update(&fm, &in), 0U);
	}
}

ZTEST(fault, test_supply_window_with_persistence_and_hysteresis)
{
	struct mc_fault_in in = nominal(0U);

	in.vm = 8.5f;
	in.now_us = 0U;
	zassert_equal(mc_fault_update(&fm, &in), 0U);
	in.now_us = 4900U;
	zassert_equal(mc_fault_update(&fm, &in), 0U, "short dip ignored");
	in.now_us = 5000U;
	zassert_equal(mc_fault_update(&fm, &in), MC_FAULT_UNDERVOLTAGE);

	in.vm = 9.2f; /* above trip but inside hysteresis */
	zassert_equal(mc_fault_clear(&fm, &in), MC_FAULT_UNDERVOLTAGE);
	in.vm = 9.6f;
	zassert_equal(mc_fault_clear(&fm, &in), 0U);

	in.vm = 16.0f;
	in.now_us = 10000U;
	(void)mc_fault_update(&fm, &in);
	in.now_us = 15000U;
	zassert_equal(mc_fault_update(&fm, &in), MC_FAULT_OVERVOLTAGE);
	in.vm = 14.8f;
	zassert_equal(mc_fault_clear(&fm, &in), MC_FAULT_OVERVOLTAGE);
	in.vm = 12.0f;
	zassert_equal(mc_fault_clear(&fm, &in), 0U);
}

ZTEST(fault, test_command_timeout)
{
	struct mc_fault_in in = nominal(1000U);

	in.timeout_armed = true;
	mc_fault_cmd_received(&fm, 1000U);
	for (uint32_t t = 1000U; t <= 201000U; t += 1000U) {
		in.now_us = t;
		zassert_equal(mc_fault_update(&fm, &in), 0U, "t=%u", t);
	}
	/* refreshed command keeps it alive */
	mc_fault_cmd_received(&fm, 150000U);
	in.now_us = 350000U;
	zassert_equal(mc_fault_update(&fm, &in), 0U);
	in.now_us = 350001U;
	zassert_equal(mc_fault_update(&fm, &in), MC_FAULT_CMD_TIMEOUT);

	/* clear re-starts the watchdog window from 'now' */
	zassert_equal(mc_fault_clear(&fm, &in), 0U);
	in.now_us += 100000U;
	zassert_equal(mc_fault_update(&fm, &in), 0U);

	/* disarmed watchdog never trips */
	in.timeout_armed = false;
	in.now_us += 10000000U;
	zassert_equal(mc_fault_update(&fm, &in), 0U);
}

ZTEST(fault, test_timer_wraparound)
{
	struct mc_fault_in in = nominal(0xFFFF0000U);

	in.timeout_armed = true;
	mc_fault_cmd_received(&fm, 0xFFFF0000U);
	in.now_us = 0x00010000U; /* 131 ms later, across the 32-bit wrap */
	zassert_equal(mc_fault_update(&fm, &in), 0U);
	in.now_us = 0x00030000U; /* 262 ms later */
	zassert_equal(mc_fault_update(&fm, &in), MC_FAULT_CMD_TIMEOUT);
}

ZTEST(fault, test_sensor_fault_needs_recalibration)
{
	struct mc_fault_in in = nominal(0U);

	mc_fault_set(&fm, MC_FAULT_SENSOR);
	zassert_equal(mc_fault_update(&fm, &in), MC_FAULT_SENSOR);
	zassert_equal(mc_fault_clear(&fm, &in), MC_FAULT_SENSOR);
	zassert_true(strcmp(mc_fault_name(MC_FAULT_SENSOR), "SENSOR") == 0);
	zassert_true(strcmp(mc_fault_name(MC_FAULT_OVERCURRENT | MC_FAULT_STALL), "OVERCURRENT") == 0);
}

ZTEST_SUITE(fault, NULL, NULL, before, NULL, NULL);
