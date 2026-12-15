/*
 * FOC SIL harness: scenario reset, logging of firmware status + plant
 * truth, online statistics, step metrics.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef FOC_SIL_COMMON_H_
#define FOC_SIL_COMMON_H_

#include <stdbool.h>
#include <stdint.h>

#include "foc/foc_ctrl.h"

struct foc_row {
	float t;
	float rpm_ref, rpm_true, rpm_est, rpm_obs;
	float id_ref, iq_ref, id, iq, id_true, iq_true;
	float vd, vq, m, vdc;
	float th_true, th_obs, th_enc;   /**< [rad el] */
	float err_obs_deg, err_enc_deg;  /**< estimate - true [deg el] */
	float i_peak_true;               /**< max |phase current| [A] */
	float load_nm;
	uint8_t state, used, faults, warnings, open;
};

#define FOC_SIL_MAX_ROWS 8000

/** Plant and controller back to defaults (cfg NULL), outputs off, ready. */
void foc_sil_reset(const struct foc_cfg *cfg);

/** Time since boot of the latest sample [s] (simulated). */
float foc_sil_now(void);

/** Start logging every decim ticks (1 = 20 kHz) under scenario name. */
void foc_sil_log_start(const char *name, uint32_t decim);
uint32_t foc_sil_log_stop(void);
const struct foc_row *foc_sil_rows(void);
uint32_t foc_sil_nrows(void);

/** Online statistics, updated every tick. */
struct foc_sil_stats {
	uint32_t n;
	double sum2_obs, max_obs;  /**< |observer - true| [deg el] */
	double sum2_enc, max_enc;  /**< |encoder - true| [deg el] */
	double peak_i;             /**< max true |phase current| [A] */
	float t_over;              /**< first sample with true |i| > i_over (or -1) */
	float t_fault;             /**< first sample with a fault bit (or -1) */
	float t_open;              /**< first sample with the phases open after t_fault */
	float t_warn;              /**< first sample with a warning bit (or -1) */
	uint8_t faults, warnings;
	float min_rpm;
};

/** Reset the statistics; i_over is the true-current threshold for t_over. */
void foc_sil_stats_start(float i_over);
/** Statistics of the observer error only while running on any angle and
 *  above min_rpm (0 = always).
 */
void foc_sil_stats_get(struct foc_sil_stats *s);

/** Hook called every tick with the status (tests may install one). */
typedef void (*foc_sil_hook_t)(const struct foc_status *s);
void foc_sil_set_hook(foc_sil_hook_t h);

struct foc_step {
	float rise_s;        /**< 10 % -> 90 % */
	float overshoot_pct;
	float settle_s;      /**< last exit from the band, relative to t_step */
	float sse_pct;       /**< mean error over the final window, % of the step */
	float t90_s;         /**< first reach of 90 %, relative to t_step */
};

enum foc_col { COL_RPM = 0, COL_ID, COL_IQ };

/** Step metrics on the logged rows of column col (true values). */
void foc_sil_step(enum foc_col col, float t_step, float y0, float y1, float band_pct,
		  float final_window_s, struct foc_step *m);

void foc_sil_metric(const char *scenario, const char *name, double v);

/** Run the motor for t seconds of simulated time. */
void foc_sil_run(float t);

#endif /* FOC_SIL_COMMON_H_ */
