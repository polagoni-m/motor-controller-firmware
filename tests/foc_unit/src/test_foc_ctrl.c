/*
 * Controller unit tests: gain design, sensing and protection, encoder
 * angle, command checks, and closed-loop properties (decoupling,
 * anti-windup) with the plant model stepped directly (no RTOS threads).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include <zephyr/ztest.h>

#include "foc/foc_ctrl.h"
#include "plant/pmsm.h"

static struct foc_ctrl c;
static struct pmsm pl;

static void bench_init(const struct foc_cfg *cfg, const struct pmsm_params *pp)
{
	struct foc_cfg dc;
	struct pmsm_params dp;

	if (cfg == NULL) {
		foc_default_cfg(&dc);
		cfg = &dc;
	}
	if (pp == NULL) {
		pmsm_default_params(&dp);
		pp = &dp;
	}
	pmsm_init(&pl, pp);
	foc_ctrl_init(&c, cfg);
}

/* one current-loop period of plant + controller, as the application does */
static void bench_tick(void)
{
	struct foc_in in;
	struct foc_out out;

	pmsm_advance_period(&pl);
	pmsm_sample(&pl);
	in.ia_raw = pl.adc_ia;
	in.ib_raw = pl.adc_ib;
	in.vdc_raw = pl.adc_vdc;
	in.enc_raw = pl.enc_raw;
	foc_ctrl_fast_step(&c, &in, &out);
	if (foc_ctrl_speed_due(&c)) {
		foc_ctrl_speed_step(&c);
	}
	pmsm_set_duty(&pl, out.da, out.db, out.dc, out.enable);
}

static void bench_run(float t)
{
	const int n = (int)(t / c.cfg.ts + 0.5f);

	for (int k = 0; k < n; k++) {
		bench_tick();
	}
}

/* raw inputs without the plant */
static void raw_step(uint16_t ia, uint16_t ib, uint16_t vdc, uint32_t enc)
{
	struct foc_in in = {ia, ib, vdc, enc};
	struct foc_out out;

	foc_ctrl_fast_step(&c, &in, &out);
}

static uint16_t vdc_code(float v)
{
	return (uint16_t)(v / c.cfg.vdc_lsb_v + 0.5f);
}

ZTEST(foc_ctrl, test_gain_design_pole_zero_cancellation)
{
	struct foc_cfg cfg;
	struct foc_gains g;

	foc_default_cfg(&cfg);
	foc_design(&cfg, &g);
	const float wc = FOC_TWO_PI * cfg.current_bw_hz;

	/* PI zero ki/kp = Rs/L: cancels the electrical pole of each axis */
	zassert_within(g.kp_d, wc * cfg.motor.ld, 1e-6f);
	zassert_within(g.kp_q, wc * cfg.motor.lq, 1e-6f);
	zassert_within(g.ki_d / g.kp_d, cfg.motor.rs / cfg.motor.ld, 1e-2f);
	zassert_within(g.ki_q / g.kp_q, cfg.motor.rs / cfg.motor.lq, 1e-2f);
	/* speed: kp = wc J / Kt, Kt = 1.5 pp lambda */
	const float kt = 1.5f * cfg.motor.pp * cfg.motor.lambda;
	const float ww = FOC_TWO_PI * cfg.speed_bw_hz;

	zassert_within(g.kp_w, ww * cfg.motor.j / kt, 1e-6f);
	zassert_within(g.ki_w, g.kp_w * ww / cfg.speed_zero_ratio, 1e-4f);
}

ZTEST(foc_ctrl, test_offset_calibration_and_scaling)
{
	bench_init(NULL, NULL);
	for (int k = 0; k < c.cfg.calib_samples - 1; k++) {
		raw_step(2060, 2040, vdc_code(18.0f), 0);
		zassert_equal(c.state, FOC_ST_INIT);
	}
	raw_step(2060, 2040, vdc_code(18.0f), 0);
	zassert_equal(c.state, FOC_ST_READY);
	zassert_within(c.off_a, 2060.0f, 1e-3f);
	zassert_within(c.off_b, 2040.0f, 1e-3f);
	/* +41 counts = 1.0 A at 24.4 mA/LSB */
	raw_step(2060 + 41, 2040 - 41, vdc_code(18.0f), 0);
	zassert_within(c.ia, 41.0f * c.cfg.i_lsb_a, 1e-4f);
	zassert_within(c.ib, -41.0f * c.cfg.i_lsb_a, 1e-4f);
	zassert_within(c.ic, 0.0f, 1e-4f);
	zassert_within(c.vdc, 18.0f, 0.02f);
}

static void calibrate_raw(void)
{
	bench_init(NULL, NULL);
	for (int k = 0; k < c.cfg.calib_samples; k++) {
		raw_step(2048, 2048, vdc_code(18.0f), 0);
	}
	zassert_equal(c.state, FOC_ST_READY);
}

ZTEST(foc_ctrl, test_overcurrent_trips_on_any_phase)
{
	/* |ia| above 45 A */
	calibrate_raw();
	raw_step(2048 + (uint16_t)(46.0f / c.cfg.i_lsb_a), 2048, vdc_code(18.0f), 0);
	zassert_equal(c.faults, FOC_FAULT_OC);
	zassert_equal(c.state, FOC_ST_FAULT);
	zassert_false(c.out.enable);
	/* ic = -(ia + ib) above the limit while ia, ib are not */
	calibrate_raw();
	const uint16_t d = (uint16_t)(30.0f / c.cfg.i_lsb_a);

	raw_step(2048 + d, 2048 + d, vdc_code(18.0f), 0);
	zassert_equal(c.faults, FOC_FAULT_OC);
	/* a code at the ADC rail is beyond the sensed range */
	calibrate_raw();
	raw_step(4095, 2048, vdc_code(18.0f), 0);
	zassert_equal(c.faults, FOC_FAULT_OC);
	/* commands refused until cleared */
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_SPEED, 1000.0f, 0.0f), FOC_CMD_ERR_FAULT);
	zassert_equal(foc_ctrl_clear_faults(&c), 0);
	zassert_equal(c.state, FOC_ST_READY);
}

ZTEST(foc_ctrl, test_bus_voltage_limits)
{
	calibrate_raw();
	for (int k = 0; k < 60; k++) { /* filter: ~0.5 ms */
		raw_step(2048, 2048, vdc_code(10.0f), 0);
	}
	zassert_equal(c.faults, FOC_FAULT_UV);
	calibrate_raw();
	for (int k = 0; k < 60; k++) {
		raw_step(2048, 2048, vdc_code(25.0f), 0);
	}
	zassert_equal(c.faults, FOC_FAULT_OV);
}

ZTEST(foc_ctrl, test_encoder_angle_and_counter_wrap)
{
	calibrate_raw();
	/* offset 0: 1/8 mechanical rev = 1/4 electrical rev with 2 pole pairs */
	raw_step(2048, 2048, vdc_code(18.0f), 512);
	zassert_within(c.theta_enc, 0.5f * FOC_PI, 1e-4f);
	/* the 16-bit counter wraps from 65535 to 0 between samples */
	calibrate_raw();
	raw_step(2048, 2048, vdc_code(18.0f), 65530);
	const float th0 = c.theta_enc;

	raw_step(2048, 2048, vdc_code(18.0f), 4); /* +10 counts */
	const float dth = foc_wrap_pi(c.theta_enc - th0);

	zassert_within(dth, 2.0f * FOC_TWO_PI * 10.0f / 4096.0f, 1e-4f);
}

ZTEST(foc_ctrl, test_command_checks)
{
	struct foc_cfg cfg;

	bench_init(NULL, NULL);
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_SPEED, 1000.0f, 0.0f), FOC_CMD_ERR_STATE);
	calibrate_raw();
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_SPEED, 20000.0f, 0.0f), FOC_CMD_ERR_RANGE);
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_CURRENT, 30.0f, 30.0f), FOC_CMD_ERR_RANGE);
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_VOLTAGE, 12.0f, 0.0f), FOC_CMD_ERR_RANGE);
	/* first start with an encoder runs the alignment */
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_SPEED, 1000.0f, 0.0f), FOC_CMD_OK);
	zassert_equal(c.state, FOC_ST_ALIGN);
	zassert_equal(foc_ctrl_set_source(&c, FOC_SRC_SENSORLESS), -1, "busy");
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_DISABLED, 0.0f, 0.0f), FOC_CMD_OK);
	zassert_equal(c.state, FOC_ST_READY);
	/* sensorless: no current mode (no angle at standstill), I-f start */
	foc_default_cfg(&cfg);
	zassert_equal(foc_ctrl_set_source(&c, FOC_SRC_SENSORLESS), 0);
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_CURRENT, 0.0f, 5.0f), FOC_CMD_ERR_STATE);
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_SPEED, -3000.0f, 0.0f), FOC_CMD_OK);
	zassert_equal(c.state, FOC_ST_STARTUP);
	zassert_equal(c.dir, -1);
}

/* Closed loop: encoder alignment, then the d-axis disturbance caused by
 * a q-axis current step at speed, with and without decoupling.
 */
static float id_excursion(bool decouple)
{
	struct foc_cfg cfg;
	float worst = 0.0f;

	foc_default_cfg(&cfg);
	cfg.decouple = decouple;
	bench_init(&cfg, NULL);
	bench_run(0.06f);
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_CURRENT, 0.0f, 0.0f), FOC_CMD_OK);
	bench_run(0.35f);
	zassert_true(c.enc_cal);
	/* spin the rotor at 8000 rpm with the plant's speed state */
	pl.wm = 8000.0f * FOC_TWO_PI / 60.0f;
	pmsm_set_locked(&pl, false);
	bench_run(0.01f);
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_CURRENT, 0.0f, 15.0f), FOC_CMD_OK);
	for (int k = 0; k < 100; k++) {
		pl.wm = 8000.0f * FOC_TWO_PI / 60.0f; /* hold the speed */
		bench_tick();
		worst = fmaxf(worst, fabsf((float)pl.id));
	}
	return worst;
}

ZTEST(foc_ctrl, test_decoupling_reduces_cross_coupling)
{
	const float with = id_excursion(true);
	const float without = id_excursion(false);

	TC_PRINT("peak |id| during a 15 A iq step at 8000 rpm: %.3f A decoupled, %.3f A not\n",
		 (double)with, (double)without);
	zassert_true(with < 0.5f * without, "with %g without %g", (double)with,
		     (double)without);
}

ZTEST(foc_ctrl, test_current_anti_windup_under_voltage_limit)
{
	struct pmsm_params pp;

	pmsm_default_params(&pp);
	pp.vbat = 15.0f; /* low bus: the voltage limit is reached at speed */
	bench_init(NULL, &pp);
	c.cfg.vdc_min = 10.0f;
	bench_run(0.06f);
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_CURRENT, 0.0f, 0.0f), FOC_CMD_OK);
	bench_run(0.35f);
	pl.wm = 11000.0f * FOC_TWO_PI / 60.0f;
	bench_run(0.01f);
	/* 30 A at 11000 rpm needs more than 0.96 * 15 V / sqrt3 */
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_CURRENT, 0.0f, 30.0f), FOC_CMD_OK);
	for (int k = 0; k < 2000; k++) {
		pl.wm = 11000.0f * FOC_TWO_PI / 60.0f;
		bench_tick();
	}
	const float vmax = c.cfg.m_max * c.vdc * FOC_INV_SQRT3;

	zassert_true(c.pi_q.saturated);
	zassert_true(hypotf(c.v_dq.d, c.v_dq.q) <= vmax * 1.001f);
	/* back-calculation keeps the integrator near the limit */
	zassert_true(fabsf(c.pi_q.integ) < 2.0f * vmax, "integ %g", (double)c.pi_q.integ);
	/* and the loop recovers at once when the request becomes feasible */
	zassert_equal(foc_ctrl_command(&c, FOC_MODE_CURRENT, 0.0f, 2.0f), FOC_CMD_OK);
	for (int k = 0; k < 40; k++) { /* 2 ms */
		pl.wm = 11000.0f * FOC_TWO_PI / 60.0f;
		bench_tick();
	}
	zassert_within(pl.iq, 2.0, 0.3, "iq %g", pl.iq);
}

ZTEST_SUITE(foc_ctrl, NULL, NULL, NULL, NULL, NULL);
