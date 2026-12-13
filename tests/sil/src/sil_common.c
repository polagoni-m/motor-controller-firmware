/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "hal_sim.h"
#include "motor.h"
#include "sil_common.h"

static struct sil_row rows[SIL_MAX_ROWS];
static volatile uint32_t n_rows;
static uint32_t decimation;
static uint32_t start_tick;
static bool started;
static const char *log_name;
static float gear = 47.0f;

static void probe(const struct motor_probe_sample *s)
{
	if (!started) {
		start_tick = s->tick;
		started = true;
	}
	const uint32_t k = s->tick - start_tick;

	if ((k % decimation) != 0U || n_rows >= SIL_MAX_ROWS) {
		return;
	}
	struct sim_truth tr;

	sim_get_truth(&tr);

	struct sil_row *r = &rows[n_rows];

	r->t = (float)k * (float)CONFIG_MOTOR_CTRL_PERIOD_US * 1e-6f;
	r->w_ref = mc_rad_s_motor_to_rpm_out(s->w_ref, gear);
	r->rpm = (float)tr.rpm_out;
	r->rpm_est = mc_rad_s_motor_to_rpm_out(s->omega, gear);
	r->i_ref = s->i_ref;
	r->i_true = (float)tr.i;
	r->i_hat = s->i_hat;
	r->i_bus = s->i_bus;
	r->duty = s->duty;
	r->vm = s->vm;
	r->load_mnm = (float)(tr.tau_load * 1e3);
	r->mode = s->mode;
	r->faults = s->faults;
	n_rows = n_rows + 1U;
}

void sil_reset(const struct mc_ctrl_cfg *cfg)
{
	struct mc_ctrl_cfg def;

	if (cfg == NULL) {
		mc_ctrl_default_cfg(&def);
		cfg = &def;
	}
	gear = cfg->motor.gear_ratio;
	(void)motor_command(MC_MODE_DISABLED, 0.0f, false);
	k_sleep(K_MSEC(2));
	sim_reset(NULL);
	motor_reconfigure(cfg);
	(void)motor_clear_faults();
	/* let filters (VM, encoder window) settle with the motor at rest */
	k_sleep(K_MSEC(50));
}

void sil_log_start(const char *name, uint32_t decim)
{
	motor_set_probe(NULL);
	n_rows = 0U;
	started = false;
	decimation = (decim == 0U) ? 1U : decim;
	log_name = name;
	motor_set_probe(probe);
}

uint32_t sil_log_stop(void)
{
	motor_set_probe(NULL);
#ifdef CONFIG_SIL_CSV
	printk("@csvhdr,%s,t,w_ref,rpm,rpm_est,i_ref,i_true,i_hat,i_bus,duty,vm,load_mnm,mode,"
	       "faults\n",
	       log_name);
	for (uint32_t k = 0; k < n_rows; k++) {
		const struct sil_row *r = &rows[k];

		printk("@csv,%s,%.5f,%.3f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.3f,%u,%u\n",
		       log_name, (double)r->t, (double)r->w_ref, (double)r->rpm,
		       (double)r->rpm_est, (double)r->i_ref, (double)r->i_true,
		       (double)r->i_hat, (double)r->i_bus, (double)r->duty, (double)r->vm,
		       (double)r->load_mnm, r->mode, r->faults);
	}
#endif
	return n_rows;
}

const struct sil_row *sil_rows(void)
{
	return rows;
}

static float col_val(const struct sil_row *r, int col)
{
	return (col == 0) ? r->rpm : r->i_true;
}

void sil_step_metrics(int col, float t_step, float y0, float y1, float band_pct,
		      float final_window_s, struct step_metrics *m)
{
	const float dy = y1 - y0;
	const float band = fabsf(dy) * band_pct / 100.0f;
	const float t_end = rows[n_rows - 1U].t;
	float t10 = -1.0f, t90 = -1.0f, peak = y0, settle = t_step;
	double sum = 0.0;
	uint32_t n = 0U;

	for (uint32_t k = 0; k < n_rows; k++) {
		const struct sil_row *r = &rows[k];
		const float y = col_val(r, col);

		if (r->t < t_step) {
			continue;
		}
		const float prog = (y - y0) / dy; /* works for either step sign */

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
	m->peak = peak;
	m->overshoot_pct = fmaxf(0.0f, (peak - y1) / dy * 100.0f);
	m->settle_s = settle - t_step;
	m->sse_pct = (n > 0U) ? (float)(sum / (double)n) / fabsf(y1) * 100.0f : NAN;
}

void sil_metric(const char *scenario, const char *name, double v)
{
	printk("@metric,%s,%s,%.6f\n", scenario, name, v);
}
