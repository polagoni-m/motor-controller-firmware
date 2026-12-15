/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "foc_hal_sim.h"
#include "foc_motor.h"
#include "foc_sil_common.h"

#define RAD2DEG 57.29577951308232

static struct foc_row rows[FOC_SIL_MAX_ROWS];
static volatile uint32_t n_rows;
static uint32_t decimation = 1U;
static uint32_t k_log;
static bool logging;
static const char *log_name;
static volatile float t_now;

static struct foc_sil_stats st;
static float i_over_thr = 1e9f;
static foc_sil_hook_t hook;

static double wrap_deg(double x)
{
	x = fmod(x + 180.0, 360.0);
	if (x < 0.0) {
		x += 360.0;
	}
	return x - 180.0;
}

static void probe(const struct foc_status *s)
{
	struct foc_sim_truth tr;

	foc_sim_get_truth(&tr);
	t_now = (float)tr.t;

	const double e_obs = wrap_deg(((double)s->theta_obs - tr.theta_e) * RAD2DEG);
	const double e_enc = wrap_deg(((double)s->theta_enc - tr.theta_e) * RAD2DEG);
	const double ipk = fmax(fabs(tr.ia), fmax(fabs(tr.ib), fabs(tr.ic)));

	/* statistics */
	st.n++;
	st.sum2_obs += e_obs * e_obs;
	st.max_obs = fmax(st.max_obs, fabs(e_obs));
	st.sum2_enc += e_enc * e_enc;
	st.max_enc = fmax(st.max_enc, fabs(e_enc));
	st.peak_i = fmax(st.peak_i, ipk);
	if (st.t_over < 0.0f && ipk > (double)i_over_thr) {
		st.t_over = t_now;
	}
	if (st.t_fault < 0.0f && s->faults != 0U) {
		st.t_fault = t_now;
		st.faults = s->faults;
	}
	if (st.t_fault >= 0.0f && st.t_open < 0.0f && tr.open) {
		st.t_open = t_now;
	}
	if (st.t_warn < 0.0f && s->warnings != 0U) {
		st.t_warn = t_now;
		st.warnings = s->warnings;
	}
	if ((float)tr.rpm < st.min_rpm) {
		st.min_rpm = (float)tr.rpm;
	}

	if (hook != NULL) {
		hook(s);
	}

	if (!logging) {
		return;
	}
	const uint32_t k = k_log++;

	if ((k % decimation) != 0U || n_rows >= FOC_SIL_MAX_ROWS) {
		return;
	}
	struct foc_row *r = &rows[n_rows];

	r->t = t_now;
	r->rpm_ref = s->rpm_ref;
	r->rpm_true = (float)tr.rpm;
	r->rpm_est = s->rpm;
	r->rpm_obs = s->rpm_obs;
	r->id_ref = s->id_ref;
	r->iq_ref = s->iq_ref;
	r->id = s->id;
	r->iq = s->iq;
	r->id_true = (float)tr.id;
	r->iq_true = (float)tr.iq;
	r->vd = s->vd;
	r->vq = s->vq;
	r->m = s->m;
	r->vdc = s->vdc;
	r->th_true = (float)tr.theta_e;
	r->th_obs = s->theta_obs;
	r->th_enc = s->theta_enc;
	r->err_obs_deg = (float)e_obs;
	r->err_enc_deg = (float)e_enc;
	r->i_peak_true = (float)ipk;
	r->load_nm = (float)tr.tau_load;
	r->state = (uint8_t)s->state;
	r->used = (uint8_t)s->used;
	r->faults = s->faults;
	r->warnings = s->warnings;
	r->open = tr.open ? 1U : 0U;
	n_rows = n_rows + 1U;
}

void foc_sil_reset(const struct foc_cfg *cfg)
{
	struct foc_cfg def;

	if (cfg == NULL) {
		foc_default_cfg(&def);
		cfg = &def;
	}
	foc_motor_set_probe(NULL);
	(void)foc_motor_command(FOC_MODE_DISABLED, 0.0f, 0.0f);
	k_sleep(K_MSEC(1));
	foc_sim_reset(NULL);
	foc_motor_reconfigure(cfg);
	(void)foc_motor_clear_faults();
	hook = NULL;
	logging = false;
	foc_sil_stats_start(1e9f);
	foc_motor_set_probe(probe);
	k_sleep(K_MSEC(5));
}

float foc_sil_now(void)
{
	return t_now;
}

void foc_sil_log_start(const char *name, uint32_t decim)
{
	logging = false;
	n_rows = 0U;
	k_log = 0U;
	decimation = (decim == 0U) ? 1U : decim;
	log_name = name;
	logging = true;
}

uint32_t foc_sil_log_stop(void)
{
	logging = false;
#ifdef CONFIG_FOC_SIL_CSV
	printk("@csvhdr,%s,t,rpm_ref,rpm_true,rpm_est,rpm_obs,id_ref,iq_ref,id,iq,id_true,"
	       "iq_true,vd,vq,m,vdc,th_true,th_obs,th_enc,err_obs_deg,err_enc_deg,i_peak_true,"
	       "load_nm,state,used,faults,warnings,open\n",
	       log_name);
	for (uint32_t k = 0; k < n_rows; k++) {
		const struct foc_row *r = &rows[k];

		printk("@csv,%s,%.6f,%.1f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
		       "%.4f,%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.4f,%u,%u,%u,%u,%u\n",
		       log_name, (double)r->t, (double)r->rpm_ref, (double)r->rpm_true,
		       (double)r->rpm_est, (double)r->rpm_obs, (double)r->id_ref,
		       (double)r->iq_ref, (double)r->id, (double)r->iq, (double)r->id_true,
		       (double)r->iq_true, (double)r->vd, (double)r->vq, (double)r->m,
		       (double)r->vdc, (double)r->th_true, (double)r->th_obs, (double)r->th_enc,
		       (double)r->err_obs_deg, (double)r->err_enc_deg, (double)r->i_peak_true,
		       (double)r->load_nm, r->state, r->used, r->faults, r->warnings, r->open);
	}
#endif
	return n_rows;
}

const struct foc_row *foc_sil_rows(void)
{
	return rows;
}

uint32_t foc_sil_nrows(void)
{
	return n_rows;
}

void foc_sil_stats_start(float i_over)
{
	struct foc_sil_stats z = {0};

	z.t_over = -1.0f;
	z.t_fault = -1.0f;
	z.t_open = -1.0f;
	z.t_warn = -1.0f;
	z.min_rpm = 1e9f;
	i_over_thr = i_over;
	st = z;
}

void foc_sil_stats_get(struct foc_sil_stats *s)
{
	*s = st;
}

void foc_sil_set_hook(foc_sil_hook_t h)
{
	hook = h;
}

static float col_val(const struct foc_row *r, enum foc_col col)
{
	switch (col) {
	case COL_ID:
		return r->id_true;
	case COL_IQ:
		return r->iq_true;
	default:
		return r->rpm_true;
	}
}

void foc_sil_step(enum foc_col col, float t_step, float y0, float y1, float band_pct,
		  float final_window_s, struct foc_step *m)
{
	const float dy = y1 - y0;
	const float band = fabsf(dy) * band_pct / 100.0f;
	const float t_end = rows[n_rows - 1U].t;
	float t10 = -1.0f, t90 = -1.0f, peak = y0, settle = t_step;
	double sum = 0.0;
	uint32_t n = 0U;

	for (uint32_t k = 0; k < n_rows; k++) {
		const struct foc_row *r = &rows[k];
		const float y = col_val(r, col);

		if (r->t < t_step) {
			continue;
		}
		const float prog = (y - y0) / dy;

		if (t10 < 0.0f && prog >= 0.1f) {
			t10 = r->t;
		}
		if (t90 < 0.0f && prog >= 0.9f) {
			t90 = r->t;
		}
		if ((y - peak) * dy > 0.0f) {
			peak = y;
		}
		if (fabsf(y - y1) > band) {
			settle = r->t;
		}
		if (r->t >= t_end - final_window_s) {
			sum += (double)(y1 - y);
			n++;
		}
	}
	m->rise_s = (t10 >= 0.0f && t90 >= 0.0f) ? (t90 - t10) : -1.0f;
	m->t90_s = (t90 >= 0.0f) ? (t90 - t_step) : -1.0f;
	m->overshoot_pct = fmaxf(0.0f, (peak - y1) / dy * 100.0f);
	m->settle_s = settle - t_step;
	m->sse_pct = (n > 0U) ? (float)(sum / (double)n) / fabsf(dy) * 100.0f : NAN;
}

void foc_sil_metric(const char *scenario, const char *name, double v)
{
	printk("@metric,%s,%s,%.6g\n", scenario, name, v);
}

void foc_sil_run(float t)
{
	k_sleep(K_USEC((int64_t)(t * 1e6f)));
}
