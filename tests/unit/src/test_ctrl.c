/*
 * Controller state machine and safe-state behaviour without a plant.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <zephyr/ztest.h>

#include "motorctl/ctrl.h"

static struct mc_ctrl c;
static struct mc_ctrl_cfg cfg;
static uint32_t now_us;
static struct mc_bridge_out out;

static uint16_t vm_code(float v)
{
	return (uint16_t)(v * 22.0f / 122.0f / 3.3f * 4095.0f + 0.5f);
}

static void step(int n, float vm, uint16_t is_raw)
{
	for (int k = 0; k < n; k++) {
		const struct mc_ctrl_in in = {
			.now_us = now_us, .isense_raw = is_raw, .vm_raw = vm_code(vm),
		};

		mc_ctrl_fast_step(&c, &in, &out);
		if (mc_ctrl_speed_due(&c)) {
			mc_ctrl_speed_step(&c, 0U);
		}
		now_us += 100U;
	}
}

static void before(void *f)
{
	ARG_UNUSED(f);
	mc_ctrl_default_cfg(&cfg);
	mc_ctrl_init(&c, &cfg);
	now_us = 0U;
}

ZTEST(ctrl, test_design_gains)
{
	struct mc_gains g;
	const float wci = 2.0f * 3.14159265f * 400.0f;
	const float wcs = 2.0f * 3.14159265f * 10.0f;

	mc_ctrl_design(&cfg, &g);
	zassert_within(g.kp_i, 1.5e-3f * wci, 1e-3f);
	zassert_within(g.ki_i, 2.67f * wci, 1.0f);
	zassert_within(g.kp_w, 1.5e-6f * wcs / 0.0112f, 1e-6f);
	zassert_within(g.ki_w, g.kp_w * 0.25f * wcs, 1e-5f);
	/* bandwidth separation required by the cascade design */
	zassert_true(cfg.current_bw_hz >= 10.0f * cfg.speed_bw_hz);
}

ZTEST(ctrl, test_calibration_then_ready)
{
	zassert_equal(c.state, MC_STATE_INIT);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_SPEED, 50.0f, false), MC_CMD_ERR_STATE);
	step(255, 12.0f, 15U);
	zassert_equal(c.state, MC_STATE_INIT);
	zassert_true(out.in1 == 0.0f && out.in2 == 0.0f, "coast while calibrating");
	step(1, 12.0f, 15U);
	zassert_equal(c.state, MC_STATE_READY);
	zassert_within(c.isense.offset_v, 15.0f * 3.3f / 4095.0f, 1e-4f);
}

ZTEST(ctrl, test_bad_offset_is_sensor_fault)
{
	step(256, 12.0f, 400U); /* 0.32 V with no current: broken sensor */
	zassert_equal(c.state, MC_STATE_FAULT);
	zassert_equal(mc_fault_active(&c.fm), MC_FAULT_SENSOR);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_SPEED, 10.0f, false), MC_CMD_ERR_FAULT);
}

ZTEST(ctrl, test_command_validation)
{
	step(256, 12.0f, 15U);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_SPEED, 250.0f, false), MC_CMD_ERR_RANGE);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_CURRENT, 1.6f, false), MC_CMD_ERR_RANGE);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_VOLTAGE, -1.0f, false), MC_CMD_ERR_RANGE);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_SPEED, NAN, false), MC_CMD_ERR_RANGE);
	zassert_equal(mc_ctrl_command(&c, (enum mc_mode)9, 0.0f, false), MC_CMD_ERR_MODE);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_SPEED, 100.0f, false), MC_CMD_OK);
	zassert_equal(c.state, MC_STATE_RUNNING);
	zassert_within(c.w_ref, 100.0f * 47.0f * 2.0f * 3.14159265f / 60.0f, 1e-2f);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_DISABLED, 0.0f, false), MC_CMD_OK);
	zassert_equal(c.state, MC_STATE_READY);
}

ZTEST(ctrl, test_voltage_mode_maps_to_bridge)
{
	step(256, 12.0f, 15U);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_VOLTAGE, 0.25f, false), MC_CMD_OK);
	step(1, 12.0f, 15U);
	zassert_within(out.in1, 1.0f, 1e-6f);
	zassert_within(out.in2, 0.75f, 1e-6f, "slow decay forward");
	zassert_equal(mc_ctrl_command(&c, MC_MODE_BRAKE, 0.0f, false), MC_CMD_OK);
	step(1, 12.0f, 15U);
	zassert_true(out.in1 == 1.0f && out.in2 == 1.0f);
}

ZTEST(ctrl, test_undervoltage_enters_safe_state)
{
	step(256, 12.0f, 15U);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_VOLTAGE, 0.3f, false), MC_CMD_OK);
	step(10, 12.0f, 15U);
	zassert_true(out.in1 > 0.0f);

	step(200, 7.0f, 15U); /* 20 ms at 7 V */
	zassert_equal(c.state, MC_STATE_FAULT);
	zassert_true(mc_fault_active(&c.fm) & MC_FAULT_UNDERVOLTAGE);
	zassert_equal(c.mode, MC_MODE_DISABLED);
	zassert_true(out.in1 == 0.0f && out.in2 == 0.0f, "coast in safe state");
	zassert_equal(mc_ctrl_command(&c, MC_MODE_VOLTAGE, 0.3f, false), MC_CMD_ERR_FAULT);

	zassert_equal(mc_ctrl_clear_faults(&c), MC_FAULT_UNDERVOLTAGE, "still low");
	step(200, 12.0f, 15U);
	zassert_equal(mc_ctrl_clear_faults(&c), 0U);
	zassert_equal(c.state, MC_STATE_READY);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_VOLTAGE, 0.3f, false), MC_CMD_OK);
}

ZTEST(ctrl, test_remote_command_timeout)
{
	step(256, 12.0f, 15U);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_VOLTAGE, 0.2f, true), MC_CMD_OK);
	step(1500, 12.0f, 15U); /* 150 ms: still fine */
	zassert_equal(c.state, MC_STATE_RUNNING);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_VOLTAGE, 0.2f, true), MC_CMD_OK);
	step(2000, 12.0f, 15U); /* 200 ms since refresh */
	zassert_equal(c.state, MC_STATE_RUNNING);
	step(2, 12.0f, 15U);
	zassert_equal(c.state, MC_STATE_FAULT);
	zassert_equal(mc_fault_active(&c.fm), MC_FAULT_CMD_TIMEOUT);
	zassert_true(out.in1 == 0.0f && out.in2 == 0.0f);
}

ZTEST(ctrl, test_local_command_has_no_timeout)
{
	step(256, 12.0f, 15U);
	zassert_equal(mc_ctrl_command(&c, MC_MODE_VOLTAGE, 0.2f, false), MC_CMD_OK);
	step(20000, 12.0f, 15U); /* 2 s */
	zassert_equal(c.state, MC_STATE_RUNNING);
}

ZTEST_SUITE(ctrl, NULL, NULL, before, NULL, NULL);
