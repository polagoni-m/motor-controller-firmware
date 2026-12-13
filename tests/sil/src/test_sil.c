/*
 * Closed-loop software-in-the-loop scenarios on native_sim: the real
 * application threads, controller and CAN stack run against the plant
 * model. Pass/fail limits are the design targets in docs/design.md.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "can_if.h"
#include "hal_sim.h"
#include "motor.h"
#include "motorctl/canproto.h"
#include "sil_common.h"

#define NODE CONFIG_MOTOR_NODE_ID
#define DECIM_1KHZ 10U

/* Design targets (docs/design.md) */
#define SPEC_RISE_S 0.080f
#define SPEC_OVERSHOOT_PCT 5.0f
#define SPEC_SETTLE_S 0.200f
#define SPEC_SSE_PCT 1.0f
#define SPEC_LOAD_DIP_PCT 15.0f
#define SPEC_LOAD_RECOVERY_S 0.150f
#define SPEC_ITRACK_RMS_A 0.05f

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
CAN_MSGQ_DEFINE(telem_msgq, 64);

static void *suite_setup(void)
{
	zassert_equal(motor_init(NULL), 0);
	zassert_equal(motor_wait_ready(K_MSEC(500)), 0);
	zassert_equal(can_if_init(NODE), 0);

	const struct can_filter f = {
		.id = MC_CAN_ID_TELEM_BASE + NODE, .mask = CAN_STD_ID_MASK, .flags = 0U,
	};

	zassert_true(can_add_rx_filter_msgq(can_dev, &telem_msgq, &f) >= 0);

	/* configuration used by the analysis scripts (tools/analyze_sil.py) */
	struct mc_ctrl_cfg cfg;
	struct mc_gains g;

	motor_get_cfg(&cfg);
	mc_ctrl_design(&cfg, &g);
	printk("@cfg,r,%.6g\n@cfg,l,%.6g\n@cfg,ke,%.6g\n@cfg,kt,%.6g\n@cfg,j,%.6g\n"
	       "@cfg,b,%.6g\n@cfg,gear,%.6g\n",
	       (double)cfg.motor.r, (double)cfg.motor.l, (double)cfg.motor.ke,
	       (double)cfg.motor.kt, (double)cfg.motor.j, (double)cfg.motor.b,
	       (double)cfg.motor.gear_ratio);
	printk("@cfg,ts,%.6g\n@cfg,speed_div,%u\n@cfg,current_bw_hz,%.6g\n"
	       "@cfg,speed_bw_hz,%.6g\n@cfg,speed_zero_ratio,%.6g\n@cfg,speed_sp_weight,%.6g\n",
	       (double)cfg.ts, cfg.speed_div, (double)cfg.current_bw_hz,
	       (double)cfg.speed_bw_hz, (double)cfg.speed_zero_ratio,
	       (double)cfg.speed_sp_weight);
	printk("@cfg,kp_i,%.6g\n@cfg,ki_i,%.6g\n@cfg,kp_w,%.6g\n@cfg,ki_w,%.6g\n"
	       "@cfg,i_max,%.6g\n@cfg,enc_window,%u\n@cfg,enc_cpr,%d\n@cfg,tau_f,%.6g\n",
	       (double)g.kp_i, (double)g.ki_i, (double)g.kp_w, (double)g.ki_w,
	       (double)cfg.i_max, cfg.enc.window, cfg.enc.cpr, (double)cfg.iobs.tau_f);
	return NULL;
}

static void before_each(void *f)
{
	ARG_UNUSED(f);
	sil_reset(NULL);
}

static void report_step(const char *name, const struct step_metrics *m)
{
	sil_metric(name, "rise_s", m->rise_s);
	sil_metric(name, "overshoot_pct", m->overshoot_pct);
	sil_metric(name, "settle_s", m->settle_s);
	sil_metric(name, "sse_pct", m->sse_pct);
}

/* 0 -> 120 rpm: large signal, current limit active. */
static void run_large_step(const char *name, struct step_metrics *m)
{
	sil_log_start(name, DECIM_1KHZ);
	k_sleep(K_MSEC(100));
	zassert_equal(motor_command(MC_MODE_SPEED, 120.0f, false), MC_CMD_OK);
	k_sleep(K_MSEC(700));
	(void)sil_log_stop();
	sil_step_metrics(0, 0.1f, 0.0f, 120.0f, 2.0f, 0.2f, m);
	report_step(name, m);
}

ZTEST(sil, test_speed_step_large)
{
	struct step_metrics m;

	run_large_step("speed_step", &m);
	zassert_true(m.rise_s > 0.0f && m.rise_s <= SPEC_RISE_S, "rise %f", (double)m.rise_s);
	zassert_true(m.overshoot_pct <= SPEC_OVERSHOOT_PCT, "overshoot %f",
		     (double)m.overshoot_pct);
	zassert_true(m.settle_s <= SPEC_SETTLE_S, "settle %f", (double)m.settle_s);
	zassert_true(fabsf(m.sse_pct) <= SPEC_SSE_PCT, "sse %f", (double)m.sse_pct);

	/* the speed loop never demanded more than the current limit */
	const struct sil_row *r = sil_rows();
	float i_max = 0.0f;

	for (int k = 0; k < 800; k++) {
		i_max = fmaxf(i_max, fabsf(r[k].i_true));
	}
	sil_metric("speed_step", "peak_current_a", i_max);
	zassert_true(i_max < 1.8f, "peak current %f", (double)i_max);
}

/* Baselines for the large step: plain PI (b = 1) without and with
 * anti-windup, against the final 2-DOF PI (b = 0.5) with back-calculation.
 */
ZTEST(sil, test_speed_step_baselines)
{
	struct mc_ctrl_cfg cfg;
	struct step_metrics pi_noaw, pi_aw, final;

	mc_ctrl_default_cfg(&cfg);
	cfg.speed_sp_weight = 1.0f;
	cfg.aw = MC_AW_NONE;
	sil_reset(&cfg);
	run_large_step("speed_step_pi_no_aw", &pi_noaw);

	cfg.aw = MC_AW_BACKCALC;
	sil_reset(&cfg);
	run_large_step("speed_step_pi_aw", &pi_aw);

	sil_reset(NULL);
	run_large_step("speed_step_2dof_aw", &final);

	/* integrator windup during current saturation shows up as overshoot */
	zassert_true(pi_noaw.overshoot_pct > pi_aw.overshoot_pct + 10.0f, "no-AW %f vs AW %f",
		     (double)pi_noaw.overshoot_pct, (double)pi_aw.overshoot_pct);
	zassert_true(final.overshoot_pct < pi_aw.overshoot_pct);
	zassert_true(final.overshoot_pct <= SPEC_OVERSHOOT_PCT);
	sil_reset(NULL);
}

/* 100 -> 110 rpm: small signal, compare with the linear design. */
ZTEST(sil, test_speed_step_small)
{
	struct step_metrics m;

	zassert_equal(motor_command(MC_MODE_SPEED, 100.0f, false), MC_CMD_OK);
	k_sleep(K_MSEC(600));
	sil_log_start("speed_step_small", DECIM_1KHZ);
	k_sleep(K_MSEC(100));
	zassert_equal(motor_command(MC_MODE_SPEED, 110.0f, false), MC_CMD_OK);
	k_sleep(K_MSEC(500));
	(void)sil_log_stop();
	sil_step_metrics(0, 0.1f, 100.0f, 110.0f, 10.0f, 0.2f, &m);
	report_step("speed_step_small", &m);
	zassert_true(m.rise_s > 0.0f && m.rise_s < 0.1f);
	zassert_true(fabsf(m.sse_pct) <= SPEC_SSE_PCT);
}

ZTEST(sil, test_load_step_rejection)
{
	const float target = 120.0f;
	const double load = 4.0e-3; /* N m at the motor shaft, ~0.36 A */

	zassert_equal(motor_command(MC_MODE_SPEED, target, false), MC_CMD_OK);
	k_sleep(K_MSEC(600));
	sil_log_start("load_step", DECIM_1KHZ);
	k_sleep(K_MSEC(100));
	sim_set_load(load);
	k_sleep(K_MSEC(500));
	(void)sil_log_stop();

	const struct sil_row *r = sil_rows();
	float min_rpm = target;
	float t_min = 0.0f;
	float recovered = 0.0f;

	for (int k = 0; k < 600; k++) {
		if (r[k].t >= 0.1f && r[k].rpm < min_rpm) {
			min_rpm = r[k].rpm;
			t_min = r[k].t;
		}
	}
	for (int k = 0; k < 600; k++) {
		if (r[k].t > 0.1f && fabsf(r[k].rpm - target) > 0.02f * target) {
			recovered = r[k].t;
		}
	}
	const float dip_pct = (target - min_rpm) / target * 100.0f;
	const float rec_s = (recovered > 0.0f) ? recovered - 0.1f : 0.0f;

	sil_metric("load_step", "dip_pct", dip_pct);
	sil_metric("load_step", "t_dip_s", t_min - 0.1f);
	sil_metric("load_step", "recovery_s", rec_s);
	zassert_true(dip_pct <= SPEC_LOAD_DIP_PCT, "dip %f", (double)dip_pct);
	zassert_true(rec_s <= SPEC_LOAD_RECOVERY_S, "recovery %f", (double)rec_s);
	sim_set_load(0.0);
}

ZTEST(sil, test_current_step_locked_rotor)
{
	sim_set_locked(true);
	sil_log_start("current_step", 1U);
	k_sleep(K_MSEC(10));
	zassert_equal(motor_command(MC_MODE_CURRENT, 0.8f, false), MC_CMD_OK);
	k_sleep(K_MSEC(40));
	(void)sil_log_stop();

	struct step_metrics m;

	sil_step_metrics(1, 0.01f, 0.0f, 0.8f, 5.0f, 0.02f, &m);
	report_step("current_step", &m);

	/* tracking error of the true current once the transient is over */
	const struct sil_row *r = sil_rows();
	double se = 0.0;
	int n = 0;

	for (int k = 0; k < 500; k++) {
		if (r[k].t >= 0.02f) {
			const double d = (double)r[k].i_ref - (double)r[k].i_true;

			se += d * d;
			n++;
		}
	}
	const double rms = sqrt(se / n);

	sil_metric("current_step", "tracking_rms_a", rms);
	zassert_true(m.rise_s > 0.0f && m.rise_s < 0.003f, "rise %f", (double)m.rise_s);
	zassert_true(rms < (double)SPEC_ITRACK_RMS_A, "rms %f", rms);
	(void)motor_command(MC_MODE_DISABLED, 0.0f, false);
	sim_set_locked(false);
}

ZTEST(sil, test_overcurrent_trips_to_safe_state)
{
	struct mc_ctrl_status s;

	/* Open-loop bring-up mode into a jammed rotor: 0.6 * 12 V / 2.67 Ohm
	 * would be 2.7 A; the DRV8871 regulates at ~2.1 A and the firmware
	 * trips at 1.8 A.
	 */
	sim_set_locked(true);
	sil_log_start("overcurrent", 1U);
	k_sleep(K_MSEC(5));
	zassert_equal(motor_command(MC_MODE_VOLTAGE, 0.6f, false), MC_CMD_OK);
	k_sleep(K_MSEC(25));
	(void)sil_log_stop();

	motor_get_status(&s);
	zassert_equal(s.state, MC_STATE_FAULT);
	zassert_true(s.faults & MC_FAULT_OVERCURRENT, "faults 0x%x", s.faults);
	zassert_equal(s.mode, MC_MODE_DISABLED);

	const struct sil_row *r = sil_rows();
	float t_trip = -1.0f;
	float i_peak = 0.0f;

	for (int k = 0; k < 300; k++) {
		i_peak = fmaxf(i_peak, r[k].i_true);
		if (t_trip < 0.0f && (r[k].faults & MC_FAULT_OVERCURRENT)) {
			t_trip = r[k].t;
		}
	}
	zassert_true(t_trip > 0.0f);
	sil_metric("overcurrent", "trip_after_cmd_s", t_trip - 0.005f);
	sil_metric("overcurrent", "peak_current_a", i_peak);

	/* safe state: coast, true current back to zero within 1 ms */
	struct sim_truth tr;

	sim_get_truth(&tr);
	zassert_within(tr.i, 0.0, 1e-6);
	for (int k = 0; k < 300; k++) {
		if (r[k].t > t_trip + 0.001f) {
			zassert_within(r[k].i_true, 0.0f, 1e-3f, "t=%f i=%f", (double)r[k].t,
				       (double)r[k].i_true);
		}
	}
	zassert_true(t_trip - 0.005f < 0.005f, "trip latency");

	/* commands refused until cleared; clear works once current is gone */
	zassert_equal(motor_command(MC_MODE_VOLTAGE, 0.1f, false), MC_CMD_ERR_FAULT);
	sim_set_locked(false);
	zassert_equal(motor_clear_faults(), 0U);
	zassert_equal(motor_command(MC_MODE_SPEED, 10.0f, false), MC_CMD_OK);
}

ZTEST(sil, test_stall_detection)
{
	struct mc_ctrl_status s;

	sim_set_locked(true);
	sil_log_start("stall", DECIM_1KHZ);
	k_sleep(K_MSEC(10));
	zassert_equal(motor_command(MC_MODE_SPEED, 60.0f, false), MC_CMD_OK);
	k_sleep(K_MSEC(800));
	(void)sil_log_stop();

	motor_get_status(&s);
	zassert_true(s.faults & MC_FAULT_STALL, "faults 0x%x", s.faults);

	const struct sil_row *r = sil_rows();
	float t_trip = -1.0f;

	for (int k = 0; k < 820; k++) {
		if (r[k].faults & MC_FAULT_STALL) {
			t_trip = r[k].t;
			break;
		}
	}
	sil_metric("stall", "trip_after_cmd_s", t_trip - 0.01f);
	zassert_true(t_trip - 0.01f >= 0.5f && t_trip - 0.01f < 0.6f, "t_trip %f",
		     (double)t_trip);
	sim_set_locked(false);
}

static void send_cmd(enum mc_mode mode, float sp, uint8_t counter)
{
	const struct mc_cmd c = {.mode = mode, .flags = 0U, .setpoint = sp, .counter = counter};
	struct mc_can_frame f;
	struct can_frame frame = {0};

	mc_can_encode_cmd(NODE, &c, &f);
	frame.id = f.id;
	frame.dlc = f.dlc;
	memcpy(frame.data, f.data, 8);
	zassert_equal(can_send(can_dev, &frame, K_MSEC(10), NULL, NULL), 0);
}

static float t_now_s(void)
{
	return (float)k_uptime_get() * 1e-3f;
}

ZTEST(sil, test_can_command_and_timeout)
{
	struct mc_ctrl_status s;
	struct can_frame rx;
	struct mc_telem tm = {0};
	int n_telem = 0;

	k_msgq_purge(&telem_msgq);
	sil_log_start("can_timeout", DECIM_1KHZ);
	/* host sends speed commands at 50 Hz for 0.6 s */
	for (int k = 0; k < 30; k++) {
		send_cmd(MC_MODE_SPEED, 80.0f, (uint8_t)k);
		k_sleep(K_MSEC(20));
	}
	while (k_msgq_get(&telem_msgq, &rx, K_NO_WAIT) == 0) {
		struct mc_can_frame f = {.id = rx.id, .dlc = rx.dlc};

		memcpy(f.data, rx.data, 8);
		zassert_equal(mc_can_decode_telem(NODE, &f, &tm), MC_CAN_OK);
		n_telem++;
	}
	/* 100 Hz telemetry over 0.6 s; last frame reports the speed */
	sil_metric("can_timeout", "telem_frames", n_telem);
	sil_metric("can_timeout", "telem_speed_rpm", tm.speed_rpm);
	zassert_true(n_telem >= 55 && n_telem <= 62, "telemetry frames %d", n_telem);
	zassert_within(tm.speed_rpm, 80.0f, 3.0f);
	zassert_equal(tm.mode, MC_MODE_SPEED);

	/* host goes silent: watchdog trips 200 ms after the last command */
	const float t_last = t_now_s() - 0.02f;

	motor_get_status(&s);
	zassert_equal(s.state, MC_STATE_RUNNING);
	while (true) {
		k_sleep(K_MSEC(1));
		motor_get_status(&s);
		if (s.faults != 0U || t_now_s() - t_last > 0.5f) {
			break;
		}
	}
	const float dt = t_now_s() - t_last;

	sil_metric("can_timeout", "timeout_detect_s", dt);
	zassert_equal(s.faults, MC_FAULT_CMD_TIMEOUT);
	zassert_equal(s.mode, MC_MODE_DISABLED);
	zassert_true(dt >= 0.2f && dt <= 0.21f, "dt %f", (double)dt);

	/* motor coasts down */
	k_sleep(K_MSEC(1000));
	(void)sil_log_stop();

	struct sim_truth tr;

	sim_get_truth(&tr);
	zassert_true(fabs(tr.rpm_out) < 1.0, "rpm %f", tr.rpm_out);
	zassert_within(tr.i, 0.0, 1e-6);
}

ZTEST(sil, test_can_stuck_sender_does_not_feed_watchdog)
{
	struct mc_ctrl_status s;
	struct can_if_stats st0, st1;

	can_if_get_stats(&st0);
	send_cmd(MC_MODE_SPEED, 50.0f, 7U);
	/* the same frame (same rolling counter) repeated at 100 Hz */
	for (int k = 0; k < 40; k++) {
		k_sleep(K_MSEC(10));
		send_cmd(MC_MODE_SPEED, 50.0f, 7U);
	}
	motor_get_status(&s);
	can_if_get_stats(&st1);
	zassert_true(s.faults & MC_FAULT_CMD_TIMEOUT, "faults 0x%x", s.faults);
	zassert_true(st1.rx_stale - st0.rx_stale >= 39U);
}

ZTEST(sil, test_can_rejects_out_of_range)
{
	struct mc_ctrl_status s;
	struct can_if_stats st0, st1;
	const struct mc_cmd c = {.mode = MC_MODE_SPEED, .setpoint = 500.0f, .counter = 1U};
	struct mc_can_frame f;
	struct can_frame frame = {0};

	can_if_get_stats(&st0);
	mc_can_encode_cmd(NODE, &c, &f);
	frame.id = f.id;
	frame.dlc = f.dlc;
	memcpy(frame.data, f.data, 8);
	zassert_equal(can_send(can_dev, &frame, K_MSEC(10), NULL, NULL), 0);
	k_sleep(K_MSEC(20));
	can_if_get_stats(&st1);
	motor_get_status(&s);
	zassert_equal(st1.rx_rejected - st0.rx_rejected, 1U);
	zassert_equal(s.mode, MC_MODE_DISABLED);
}

ZTEST(sil, test_undervoltage_trips)
{
	struct mc_ctrl_status s;

	zassert_equal(motor_command(MC_MODE_SPEED, 80.0f, false), MC_CMD_OK);
	k_sleep(K_MSEC(300));
	sil_log_start("undervoltage", DECIM_1KHZ);
	k_sleep(K_MSEC(20));
	sim_set_vm(8.0);
	k_sleep(K_MSEC(30));
	(void)sil_log_stop();
	motor_get_status(&s);
	zassert_true(s.faults & MC_FAULT_UNDERVOLTAGE, "faults 0x%x", s.faults);
	zassert_equal(s.mode, MC_MODE_DISABLED);

	const struct sil_row *r = sil_rows();
	float t_trip = -1.0f;

	for (int k = 0; k < 50; k++) {
		if (r[k].faults & MC_FAULT_UNDERVOLTAGE) {
			t_trip = r[k].t;
			break;
		}
	}
	sil_metric("undervoltage", "trip_after_drop_s", t_trip - 0.02f);
	zassert_true(t_trip > 0.02f && t_trip - 0.02f < 0.010f);
	sim_set_vm(12.0);
	k_sleep(K_MSEC(20));
	zassert_equal(motor_clear_faults(), 0U);
}

ZTEST(sil, test_no_control_overruns)
{
	struct motor_loop_stats ls;

	motor_get_loop_stats(&ls);
	zassert_true(ls.ticks > 1000U);
	zassert_equal(ls.overruns, 0U);
}

ZTEST_SUITE(sil, NULL, suite_setup, before_each, NULL, NULL);
