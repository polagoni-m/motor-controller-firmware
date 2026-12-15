/*
 * FOC software-in-the-loop scenarios on native_sim: the FOC application
 * threads (app/src/foc_motor.c) and controller (lib/foc) run against the
 * PMSM + inverter + sense-chain model (sim/plant/src/pmsm.c). Angle
 * errors are measured against the plant's true rotor angle. Limits:
 * foc_requirements.h.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "foc_hal_sim.h"
#include "foc_motor.h"
#include "foc_requirements.h"
#include "foc_sil_common.h"

#define DECIM_2KHZ 10U
#define DECIM_1KHZ 20U
#define LOAD_RPM 5000.0f
#define LOAD_TAU_NM 0.15f

static void *suite_setup(void)
{
	struct foc_cfg cfg;
	struct foc_gains g;

	zassert_equal(foc_motor_init(NULL), 0);
	zassert_equal(foc_motor_wait_ready(K_MSEC(500)), 0);
	foc_motor_get_cfg(&cfg);
	foc_motor_get_gains(&g);
	/* configuration for the offline analysis (tools/analyze_foc.py) */
	printk("@cfg,rs,%.6g\n@cfg,ld,%.6g\n@cfg,lq,%.6g\n@cfg,lambda,%.6g\n@cfg,pp,%.6g\n"
	       "@cfg,j,%.6g\n@cfg,b,%.6g\n",
	       (double)cfg.motor.rs, (double)cfg.motor.ld, (double)cfg.motor.lq,
	       (double)cfg.motor.lambda, (double)cfg.motor.pp, (double)cfg.motor.j,
	       (double)cfg.motor.b);
	printk("@cfg,ts,%.6g\n@cfg,speed_div,%u\n@cfg,current_bw_hz,%.6g\n@cfg,speed_bw_hz,%.6g\n"
	       "@cfg,speed_zero_ratio,%.6g\n@cfg,speed_b,%.6g\n@cfg,i_max,%.6g\n@cfg,i_trip,%.6g\n"
	       "@cfg,m_max,%.6g\n@cfg,delay_comp,%.6g\n",
	       (double)cfg.ts, cfg.speed_div, (double)cfg.current_bw_hz,
	       (double)cfg.speed_bw_hz, (double)cfg.speed_zero_ratio, (double)cfg.speed_b,
	       (double)cfg.i_max, (double)cfg.i_trip, (double)cfg.m_max,
	       (double)cfg.delay_comp);
	printk("@cfg,obs_emf_lpf_hz,%.6g\n@cfg,obs_pll_hz,%.6g\n@cfg,enc_pll_hz,%.6g\n"
	       "@cfg,obs_min_rpm,%.6g\n",
	       (double)cfg.obs.emf_lpf_hz, (double)cfg.obs.pll_hz, (double)cfg.enc_pll_hz,
	       (double)(cfg.obs.min_speed / cfg.motor.pp * 60.0f / 6.2831853f));
	printk("@cfg,kp_d,%.6g\n@cfg,ki_d,%.6g\n@cfg,kp_q,%.6g\n@cfg,ki_q,%.6g\n"
	       "@cfg,kp_w,%.6g\n@cfg,ki_w,%.6g\n",
	       (double)g.kp_d, (double)g.ki_d, (double)g.kp_q, (double)g.ki_q,
	       (double)g.kp_w, (double)g.ki_w);
	printk("@cfg,vbus,%.6g\n@cfg,load_nm,%.6g\n@cfg,load_rpm,%.6g\n",
	       (double)foc_sim_vbat(), (double)LOAD_TAU_NM, (double)LOAD_RPM);
	return NULL;
}

static void get_status(struct foc_status *s)
{
	foc_motor_get_status(s);
}

/* encoder mode: the first current command runs the alignment */
static void start_encoder(void)
{
	struct foc_status s;

	zassert_equal(foc_motor_command(FOC_MODE_CURRENT, 0.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.35f);
	get_status(&s);
	zassert_equal(s.state, FOC_ST_RUN, "state %d", s.state);
	zassert_true(s.enc_calibrated);
	zassert_true(fabsf(s.theta_enc - s.theta) < 1e-3f || s.used == FOC_USED_ENCODER);
}

static void stop(void)
{
	(void)foc_motor_command(FOC_MODE_DISABLED, 0.0f, 0.0f);
	foc_sil_run(0.002f);
}

/* ---- current loop ------------------------------------------------------ */

ZTEST(foc_sil, test_01_current_step_d)
{
	struct foc_step m;
	struct foc_sim_truth tr;
	struct foc_status fs;

	foc_sil_reset(NULL);
	start_encoder();
	/* encoder angle after the offset calibration vs the true angle */
	foc_sim_get_truth(&tr);
	get_status(&fs);
	const double e = fmod(((double)fs.theta_enc - tr.theta_e) * 57.29577951 + 540.0, 360.0) -
			 180.0;

	foc_sil_metric("align", "enc_err_deg", fabs(e));
	zassert_true(fabs(e) < 2.0, "alignment error %g deg", fabs(e));
	foc_sil_log_start("current_step_d", 1U);
	foc_sil_run(0.0005f);
	const float t_step = foc_sil_now();

	zassert_equal(foc_motor_command(FOC_MODE_CURRENT, 10.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.006f);
	foc_sil_log_stop();
	foc_sil_step(COL_ID, t_step, 0.0f, 10.0f, 2.0f, 0.001f, &m);
	foc_sil_metric("current_step_d", "rise_s", m.rise_s);
	foc_sil_metric("current_step_d", "overshoot_pct", m.overshoot_pct);
	foc_sil_metric("current_step_d", "settle_s", m.settle_s);
	foc_sil_metric("current_step_d", "sse_pct", m.sse_pct);
	foc_sil_metric("current_step_d", "abs_sse_pct", fabsf(m.sse_pct));
	stop();
	zassert_true(m.rise_s > 0.0f && m.rise_s <= REQ_I_RISE_S, "rise %g", (double)m.rise_s);
	zassert_true(m.overshoot_pct <= REQ_I_OVERSHOOT_PCT, "os %g", (double)m.overshoot_pct);
	zassert_true(m.settle_s <= REQ_I_SETTLE_S, "settle %g", (double)m.settle_s);
	zassert_true(fabsf(m.sse_pct) <= REQ_I_SSE_PCT, "sse %g", (double)m.sse_pct);
}

ZTEST(foc_sil, test_02_current_step_q_locked)
{
	struct foc_step m;
	float max_id = 0.0f;

	foc_sil_reset(NULL);
	start_encoder();
	foc_sim_set_locked(true);
	foc_sil_run(0.005f);
	foc_sil_log_start("current_step_q", 1U);
	foc_sil_run(0.0005f);
	const float t_step = foc_sil_now();

	zassert_equal(foc_motor_command(FOC_MODE_CURRENT, 0.0f, 10.0f), FOC_CMD_OK);
	foc_sil_run(0.006f);
	foc_sil_log_stop();
	stop();
	foc_sim_set_locked(false);

	const struct foc_row *r = foc_sil_rows();

	for (uint32_t k = 0; k < foc_sil_nrows(); k++) {
		max_id = fmaxf(max_id, fabsf(r[k].id_true));
	}
	foc_sil_step(COL_IQ, t_step, 0.0f, 10.0f, 2.0f, 0.001f, &m);
	foc_sil_metric("current_step_q", "rise_s", m.rise_s);
	foc_sil_metric("current_step_q", "overshoot_pct", m.overshoot_pct);
	foc_sil_metric("current_step_q", "settle_s", m.settle_s);
	foc_sil_metric("current_step_q", "sse_pct", m.sse_pct);
	foc_sil_metric("current_step_q", "max_abs_id", max_id);
	zassert_true(m.rise_s > 0.0f && m.rise_s <= REQ_IQ_RISE_S, "rise %g", (double)m.rise_s);
	zassert_true(m.overshoot_pct <= REQ_IQ_OVERSHOOT_PCT);
	zassert_true(m.settle_s <= REQ_IQ_SETTLE_S, "settle %g", (double)m.settle_s);
	zassert_true(max_id <= REQ_IQ_CROSS_A, "id %g", (double)max_id);
}

/* ---- speed loop -------------------------------------------------------- */

ZTEST(foc_sil, test_03_speed_step)
{
	struct foc_step m;

	foc_sil_reset(NULL);
	start_encoder();
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 3000.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.4f);
	foc_sil_log_start("speed_step", DECIM_2KHZ);
	foc_sil_run(0.02f);
	const float t_step = foc_sil_now();

	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 3500.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.25f);
	foc_sil_log_stop();
	stop();
	foc_sil_step(COL_RPM, t_step, 3000.0f, 3500.0f, 2.0f, 0.05f, &m);
	foc_sil_metric("speed_step", "rise_s", m.rise_s);
	foc_sil_metric("speed_step", "overshoot_pct", m.overshoot_pct);
	foc_sil_metric("speed_step", "settle_s", m.settle_s);
	foc_sil_metric("speed_step", "sse_pct", m.sse_pct);
	foc_sil_metric("speed_step", "abs_sse_pct", fabsf(m.sse_pct));
	zassert_true(m.rise_s > 0.0f && m.rise_s <= REQ_W_RISE_S, "rise %g", (double)m.rise_s);
	zassert_true(m.overshoot_pct <= REQ_W_OVERSHOOT_PCT, "os %g", (double)m.overshoot_pct);
	zassert_true(m.settle_s <= REQ_W_SETTLE_S, "settle %g", (double)m.settle_s);
	zassert_true(fabsf(m.sse_pct) <= REQ_W_SSE_PCT, "sse %g", (double)m.sse_pct);
}

ZTEST(foc_sil, test_04_speed_step_large)
{
	struct foc_step m;
	struct foc_cfg cfg;
	float iq_peak = 0.0f;

	foc_sil_reset(NULL);
	foc_motor_get_cfg(&cfg);
	start_encoder();
	foc_sil_log_start("speed_step_large", DECIM_2KHZ);
	foc_sil_run(0.01f);
	const float t_step = foc_sil_now();

	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 10000.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.25f);
	foc_sil_log_stop();
	stop();

	const struct foc_row *r = foc_sil_rows();

	for (uint32_t k = 0; k < foc_sil_nrows(); k++) {
		iq_peak = fmaxf(iq_peak, fabsf(r[k].iq_true));
	}
	foc_sil_step(COL_RPM, t_step, 0.0f, 10000.0f, 2.0f, 0.05f, &m);
	foc_sil_metric("speed_step_large", "t90_s", m.t90_s);
	foc_sil_metric("speed_step_large", "overshoot_pct", m.overshoot_pct);
	foc_sil_metric("speed_step_large", "settle_s", m.settle_s);
	foc_sil_metric("speed_step_large", "iq_peak_a", iq_peak);
	foc_sil_metric("speed_step_large", "iq_over_limit_a", fmaxf(0.0f, iq_peak - cfg.i_max));
	zassert_true(m.t90_s > 0.0f && m.t90_s <= REQ_BIG_T90_S, "t90 %g", (double)m.t90_s);
	zassert_true(m.overshoot_pct <= REQ_BIG_OVERSHOOT_PCT, "os %g", (double)m.overshoot_pct);
	zassert_true(iq_peak - cfg.i_max <= REQ_BIG_IMAX_MARGIN_A, "iq %g", (double)iq_peak);
}

ZTEST(foc_sil, test_05_load_step)
{
	const float w0 = LOAD_RPM;
	const float tau = LOAD_TAU_NM;
	float min_rpm = 1e9f, t_rec = 0.0f, iq_end = 0.0f;
	uint32_t n_end = 0U;

	foc_sil_reset(NULL);
	start_encoder();
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, w0, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.4f);
	foc_sil_log_start("load_step", DECIM_2KHZ);
	foc_sil_run(0.02f);
	const float t_load = foc_sil_now();

	foc_sim_set_load(tau);
	foc_sil_run(0.2f);
	foc_sil_log_stop();
	stop();
	foc_sim_set_load(0.0);

	const struct foc_row *r = foc_sil_rows();
	const uint32_t n = foc_sil_nrows();

	for (uint32_t k = 0; k < n; k++) {
		if (r[k].t < t_load) {
			continue;
		}
		min_rpm = fminf(min_rpm, r[k].rpm_true);
		if (fabsf(r[k].rpm_true - w0) > 0.01f * w0) {
			t_rec = r[k].t - t_load;
		}
		if (r[k].t > r[n - 1U].t - 0.05f) {
			iq_end += r[k].iq_true;
			n_end++;
		}
	}
	const float dip = (w0 - min_rpm) / w0 * 100.0f;

	foc_sil_metric("load_step", "load_nm", tau);
	foc_sil_metric("load_step", "dip_pct", dip);
	foc_sil_metric("load_step", "recovery_s", t_rec);
	foc_sil_metric("load_step", "iq_final_a", iq_end / (float)n_end);
	zassert_true(dip <= REQ_LOAD_DIP_PCT, "dip %g", (double)dip);
	zassert_true(t_rec <= REQ_LOAD_RECOVERY_S, "rec %g", (double)t_rec);
}

/* ---- observer ---------------------------------------------------------- */

ZTEST(foc_sil, test_06_observer_accuracy)
{
	static const float speeds[] = {1000.0f, 2000.0f, 4000.0f, 8000.0f, 12000.0f, 14000.0f};
	char key[32];
	double worst_rms = 0.0, worst_max = 0.0;
	struct foc_sil_stats s;
	struct foc_status fs;

	foc_sil_reset(NULL);
	start_encoder();
	foc_sil_log_start("observer_sweep", 40U);
	for (size_t k = 0; k < ARRAY_SIZE(speeds); k++) {
		zassert_equal(foc_motor_command(FOC_MODE_SPEED, speeds[k], 0.0f), FOC_CMD_OK);
		foc_sil_run(0.3f);
		foc_sil_stats_start(1e9f);
		foc_sil_run(0.1f);
		foc_sil_stats_get(&s);
		get_status(&fs);
		zassert_equal(fs.faults, 0U);

		const double rms = sqrt(s.sum2_obs / (double)s.n);
		const double rms_enc = sqrt(s.sum2_enc / (double)s.n);

		snprintk(key, sizeof(key), "rms_deg_%u", (unsigned int)speeds[k]);
		foc_sil_metric("observer", key, rms);
		snprintk(key, sizeof(key), "max_deg_%u", (unsigned int)speeds[k]);
		foc_sil_metric("observer", key, s.max_obs);
		snprintk(key, sizeof(key), "enc_rms_deg_%u", (unsigned int)speeds[k]);
		foc_sil_metric("observer", key, rms_enc);
		snprintk(key, sizeof(key), "m_%u", (unsigned int)speeds[k]);
		foc_sil_metric("observer", key, fs.m);
		if (speeds[k] >= 2000.0f) {
			worst_rms = fmax(worst_rms, rms);
			worst_max = fmax(worst_max, s.max_obs);
		}
	}
	/* loaded point */
	foc_sim_set_load(0.1);
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 6000.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.3f);
	foc_sil_stats_start(1e9f);
	foc_sil_run(0.1f);
	foc_sil_stats_get(&s);
	foc_sim_set_load(0.0);
	foc_sil_log_stop();
	stop();
	foc_sil_metric("observer", "rms_deg_6000_loaded", sqrt(s.sum2_obs / (double)s.n));
	foc_sil_metric("observer", "max_deg_6000_loaded", s.max_obs);
	worst_rms = fmax(worst_rms, sqrt(s.sum2_obs / (double)s.n));
	worst_max = fmax(worst_max, s.max_obs);
	foc_sil_metric("observer", "worst_rms_deg", worst_rms);
	foc_sil_metric("observer", "worst_max_deg", worst_max);
	zassert_true(worst_rms <= (double)REQ_OBS_RMS_DEG, "rms %g", worst_rms);
	zassert_true(worst_max <= (double)REQ_OBS_MAX_DEG, "max %g", worst_max);
}

/* ---- sensorless start-up ------------------------------------------------ */

static float ho_t = -1.0f, ho_err = 0.0f, post_max = 0.0f;
static enum foc_angle_used last_used;

static void handover_hook(const struct foc_status *s)
{
	struct foc_sim_truth tr;

	foc_sim_get_truth(&tr);
	double e = fmod(((double)s->theta_obs - tr.theta_e) * 57.29577951 + 540.0, 360.0) - 180.0;

	if (ho_t < 0.0f && s->used == FOC_USED_OBSERVER && last_used == FOC_USED_FORCED) {
		ho_t = (float)tr.t;
		ho_err = (float)fabs(e);
	}
	if (ho_t >= 0.0f && s->used == FOC_USED_OBSERVER) {
		post_max = fmaxf(post_max, (float)fabs(e));
	}
	last_used = s->used;
}

ZTEST(foc_sil, test_07_sensorless_startup)
{
	struct foc_cfg cfg;
	struct foc_sil_stats s;
	struct foc_status fs;
	const float target = 6000.0f;
	float t_reach = -1.0f;

	foc_default_cfg(&cfg);
	cfg.src = FOC_SRC_SENSORLESS;
	foc_sil_reset(&cfg);
	ho_t = -1.0f;
	post_max = 0.0f;
	last_used = FOC_USED_NONE;
	foc_sil_set_hook(handover_hook);
	foc_sil_stats_start(1e9f);
	foc_sil_log_start("sensorless_startup", DECIM_1KHZ);
	const float t0 = foc_sil_now();

	zassert_equal(foc_motor_command(FOC_MODE_SPEED, target, 0.0f), FOC_CMD_OK);
	foc_sil_run(2.5f);
	foc_sil_log_stop();
	foc_sil_stats_get(&s);
	get_status(&fs);
	foc_sil_set_hook(NULL);
	stop();

	const struct foc_row *r = foc_sil_rows();
	const uint32_t n = foc_sil_nrows();

	for (uint32_t k = 0; k < n; k++) {
		if (fabsf(r[k].rpm_true - target) > 0.02f * target) {
			t_reach = r[k].t - t0;
		}
	}
	foc_sil_metric("sensorless_startup", "handover_t_s", ho_t - t0);
	foc_sil_metric("sensorless_startup", "handover_err_deg", ho_err);
	foc_sil_metric("sensorless_startup", "post_max_err_deg", post_max);
	foc_sil_metric("sensorless_startup", "t_reach_s", t_reach);
	foc_sil_metric("sensorless_startup", "min_rpm", s.min_rpm);
	foc_sil_metric("sensorless_startup", "faults", fs.faults);
	zassert_equal(fs.faults, 0U, "faults 0x%x", fs.faults);
	zassert_true(ho_t > 0.0f, "no handover");
	zassert_true(ho_err <= REQ_SL_HANDOVER_ERR_DEG, "ho err %g", (double)ho_err);
	zassert_true(post_max <= REQ_SL_POST_MAX_DEG, "post %g", (double)post_max);
	zassert_true(t_reach <= REQ_SL_T_REACH_S, "reach %g", (double)t_reach);
	zassert_true(s.min_rpm >= REQ_SL_MIN_RPM, "min %g", (double)s.min_rpm);
}

/* ---- hybrid encoder / observer -------------------------------------------- */

#define MAX_SW 8
static float sw_t[MAX_SW], sw_rpm[MAX_SW], sw_err[MAX_SW];
static uint8_t sw_to[MAX_SW];
static int n_sw;
static enum foc_angle_used hy_last;

static void hybrid_hook(const struct foc_status *s)
{
	if (s->state == FOC_ST_RUN && hy_last != FOC_USED_NONE && hy_last != FOC_USED_FORCED &&
	    s->used != hy_last && n_sw < MAX_SW) {
		struct foc_sim_truth tr;

		foc_sim_get_truth(&tr);
		sw_t[n_sw] = (float)tr.t;
		sw_rpm[n_sw] = (float)tr.rpm;
		sw_err[n_sw] = fabsf(s->obs_err_enc) * 57.29578f;
		sw_to[n_sw] = (uint8_t)s->used;
		n_sw++;
	}
	hy_last = s->used;
}

ZTEST(foc_sil, test_08_hybrid_switching)
{
	struct foc_cfg cfg;
	struct foc_status fs;
	float max_dev = 0.0f, max_err = 0.0f;

	foc_default_cfg(&cfg);
	cfg.src = FOC_SRC_HYBRID;
	cfg.speed_slew_rpm_s = 4000.0f;
	foc_sil_reset(&cfg);
	n_sw = 0;
	hy_last = FOC_USED_NONE;
	start_encoder();
	foc_sil_set_hook(hybrid_hook);
	foc_sil_log_start("hybrid", DECIM_1KHZ);
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 6000.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(1.8f);
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 1000.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(1.6f);
	foc_sil_log_stop();
	foc_sil_set_hook(NULL);
	get_status(&fs);
	stop();

	const struct foc_row *r = foc_sil_rows();
	const uint32_t n = foc_sil_nrows();

	zassert_true(n_sw >= 2, "switches %d", n_sw);
	for (int i = 0; i < n_sw; i++) {
		char key[32];

		snprintk(key, sizeof(key), "switch%d_rpm", i);
		foc_sil_metric("hybrid", key, sw_rpm[i]);
		snprintk(key, sizeof(key), "switch%d_to", i);
		foc_sil_metric("hybrid", key, sw_to[i]);
		max_err = fmaxf(max_err, sw_err[i]);
		for (uint32_t k = 0; k < n; k++) {
			if (r[k].t >= sw_t[i] - 0.01f && r[k].t <= sw_t[i] + 0.05f) {
				const float dev = fabsf(r[k].rpm_true - r[k].rpm_ref) /
						  fmaxf(fabsf(r[k].rpm_ref), 1.0f) * 100.0f;

				max_dev = fmaxf(max_dev, dev);
			}
		}
	}
	foc_sil_metric("hybrid", "switches", n_sw);
	foc_sil_metric("hybrid", "max_dev_pct", max_dev);
	foc_sil_metric("hybrid", "switch_err_deg", max_err);
	zassert_equal(fs.faults, 0U);
	zassert_equal(sw_to[0], FOC_USED_OBSERVER);
	zassert_equal(sw_to[n_sw - 1], FOC_USED_ENCODER);
	zassert_true(max_dev <= REQ_HY_DEV_PCT, "dev %g", (double)max_dev);
	zassert_true(max_err <= REQ_HY_SWITCH_ERR_DEG, "err %g", (double)max_err);
}

/* ---- faults ------------------------------------------------------------- */

ZTEST(foc_sil, test_09_overcurrent_trip)
{
	struct foc_cfg cfg;
	struct foc_sil_stats s;
	struct foc_status fs;

	foc_sil_reset(NULL);
	foc_motor_get_cfg(&cfg);
	foc_sim_set_locked(true);
	foc_sil_stats_start(cfg.i_trip);
	foc_sil_log_start("overcurrent", 1U);
	/* open-loop voltage into a standing motor: about Vd / Rs = 86 A */
	zassert_equal(foc_motor_command(FOC_MODE_VOLTAGE, 3.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.004f);
	foc_sil_log_stop();
	foc_sil_stats_get(&s);
	get_status(&fs);
	foc_sim_set_locked(false);

	const float delay = s.t_fault - s.t_over;
	const float t_zero = s.t_open - s.t_fault;

	foc_sil_metric("overcurrent", "trip_delay_s", delay);
	foc_sil_metric("overcurrent", "peak_true_a", s.peak_i);
	foc_sil_metric("overcurrent", "t_zero_s", t_zero);
	foc_sil_metric("overcurrent", "faults", s.faults);
	zassert_true(s.t_over > 0.0f && s.t_fault > 0.0f);
	zassert_equal(s.faults & FOC_FAULT_OC, FOC_FAULT_OC);
	zassert_equal(fs.state, FOC_ST_FAULT);
	zassert_true(delay <= REQ_OC_TRIP_S, "delay %g", (double)delay);
	zassert_true(s.peak_i <= (double)REQ_OC_PEAK_A, "peak %g", s.peak_i);
	zassert_true(s.t_open > 0.0f && t_zero <= REQ_OC_ZERO_S, "zero %g", (double)t_zero);
	/* a command is refused until the fault is cleared */
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 1000.0f, 0.0f), FOC_CMD_ERR_FAULT);
	zassert_equal(foc_motor_clear_faults(), 0U);
}

static float el_max_dev;

static void el_hook(const struct foc_status *s)
{
	ARG_UNUSED(s);
	struct foc_sim_truth tr;

	foc_sim_get_truth(&tr);
	el_max_dev = fmaxf(el_max_dev, fabsf((float)tr.rpm - 6000.0f) / 60.0f);
}

ZTEST(foc_sil, test_10_encoder_loss_fallback)
{
	struct foc_sil_stats s;
	struct foc_status fs;

	foc_sil_reset(NULL);
	start_encoder();
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 6000.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.4f);
	foc_sil_log_start("enc_loss_fallback", 2U);
	foc_sil_run(0.01f);
	foc_sil_stats_start(1e9f);
	el_max_dev = 0.0f;
	foc_sil_set_hook(el_hook);
	const float t_loss = foc_sil_now();

	foc_sim_set_encoder_frozen(true);
	foc_sil_run(0.08f);
	foc_sil_log_stop();
	foc_sil_run(0.3f);
	foc_sil_set_hook(NULL);
	foc_sil_stats_get(&s);
	get_status(&fs);
	stop();
	foc_sim_set_encoder_frozen(false);

	const float detect = s.t_warn - t_loss;

	foc_sil_metric("enc_loss_fallback", "detect_s", detect);
	foc_sil_metric("enc_loss_fallback", "max_dev_pct", el_max_dev);
	foc_sil_metric("enc_loss_fallback", "faults", fs.faults);
	foc_sil_metric("enc_loss_fallback", "rpm_end", fs.rpm);
	zassert_equal(fs.faults, 0U, "faults 0x%x", fs.faults);
	zassert_equal(fs.warnings & FOC_WARN_ENC_FALLBACK, FOC_WARN_ENC_FALLBACK);
	zassert_equal(fs.used, FOC_USED_OBSERVER);
	zassert_true(s.t_warn > 0.0f && detect <= REQ_EL_DETECT_S, "detect %g", (double)detect);
	zassert_true(el_max_dev <= REQ_EL_DEV_PCT, "dev %g", (double)el_max_dev);
}

ZTEST(foc_sil, test_11_encoder_loss_low_speed_stop)
{
	struct foc_sil_stats s;
	struct foc_status fs;

	foc_sil_reset(NULL);
	start_encoder();
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 500.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.4f);
	foc_sil_log_start("enc_loss_stop", DECIM_2KHZ);
	foc_sil_stats_start(1e9f);
	const float t_loss = foc_sil_now();

	foc_sim_set_encoder_frozen(true);
	foc_sil_run(0.5f);
	foc_sil_log_stop();
	foc_sil_stats_get(&s);
	get_status(&fs);
	foc_sim_set_encoder_frozen(false);

	const float trip = s.t_fault - t_loss;

	foc_sil_metric("enc_loss_stop", "trip_s", trip);
	foc_sil_metric("enc_loss_stop", "faults", s.faults);
	foc_sil_metric("enc_loss_stop", "t_open_after_trip_s", s.t_open - s.t_fault);
	foc_sil_metric("enc_loss_stop", "min_rpm", s.min_rpm);
	zassert_equal(s.faults & FOC_FAULT_ENC, FOC_FAULT_ENC, "faults 0x%x", s.faults);
	zassert_equal(fs.state, FOC_ST_FAULT);
	zassert_true(s.t_fault > 0.0f && trip <= REQ_EL_STOP_S, "trip %g", (double)trip);
	zassert_true(s.min_rpm >= REQ_EL_STOP_MIN_RPM, "min rpm %g", (double)s.min_rpm);
	zassert_true(s.t_open > 0.0f);
	zassert_equal(foc_motor_clear_faults(), 0U);
}

ZTEST(foc_sil, test_12_observer_out_of_range_stop)
{
	struct foc_cfg cfg;
	struct foc_sil_stats s;
	struct foc_status fs;

	foc_default_cfg(&cfg);
	cfg.src = FOC_SRC_SENSORLESS;
	foc_sil_reset(&cfg);
	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 3000.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(1.6f);
	get_status(&fs);
	zassert_equal(fs.used, FOC_USED_OBSERVER);
	foc_sil_stats_start(1e9f);
	foc_sil_log_start("observer_loss", DECIM_2KHZ);
	const float t_cmd = foc_sil_now();

	zassert_equal(foc_motor_command(FOC_MODE_SPEED, 300.0f, 0.0f), FOC_CMD_OK);
	foc_sil_run(0.6f);
	foc_sil_log_stop();
	foc_sil_stats_get(&s);
	get_status(&fs);

	const float trip = s.t_fault - t_cmd;

	foc_sil_metric("observer_loss", "trip_s", trip);
	foc_sil_metric("observer_loss", "faults", s.faults);
	zassert_equal(s.faults & FOC_FAULT_OBS, FOC_FAULT_OBS, "faults 0x%x", s.faults);
	zassert_true(s.t_fault > 0.0f && trip <= REQ_OL_STOP_S, "trip %g", (double)trip);
	zassert_equal(foc_motor_clear_faults(), 0U);
}

ZTEST_SUITE(foc_sil, NULL, suite_setup, NULL, NULL, NULL);
