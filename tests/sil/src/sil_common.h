/*
 * SIL harness helpers: scenario reset, logging, step-response metrics.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef SIL_COMMON_H_
#define SIL_COMMON_H_

#include <stdbool.h>
#include <stdint.h>

#include "motorctl/ctrl.h"

struct sil_row {
	float t;        /**< seconds since log start */
	float w_ref;    /**< speed reference, output rpm */
	float rpm;      /**< true output speed (plant) */
	float rpm_est;  /**< encoder estimate, output rpm */
	float i_ref;
	float i_true;   /**< true armature current (plant) */
	float i_hat;    /**< observer estimate */
	float i_bus;    /**< measured supply current */
	float duty;
	float vm;
	float load_mnm; /**< load torque at the motor shaft [mN m] */
	uint8_t mode;
	uint8_t faults;
};

#define SIL_MAX_ROWS 6000

/** Reset plant and controller (default or given config); waits until the
 *  current-sense calibration has completed.
 */
void sil_reset(const struct mc_ctrl_cfg *cfg);

/** Start logging every @p decim control ticks (1 = 10 kHz). */
void sil_log_start(const char *name, uint32_t decim);

/** Stop logging; prints the CSV if CONFIG_SIL_CSV. Returns row count. */
uint32_t sil_log_stop(void);

const struct sil_row *sil_rows(void);

struct step_metrics {
	float rise_s;       /**< 10 % -> 90 % of the step */
	float overshoot_pct;
	float settle_s;     /**< last exit from the +-band around the target */
	float sse_pct;      /**< mean error over the final window, % of final value */
	float peak;
};

/**
 * Metrics of a step in column @p y (0 = rpm, 1 = i_true) from y0 to y1
 * applied at t_step, using rows up to t_end.
 */
void sil_step_metrics(int col, float t_step, float y0, float y1, float band_pct,
		      float final_window_s, struct step_metrics *m);

/** Print a metric line ("@metric,<scenario>,<name>,<value>"). */
void sil_metric(const char *scenario, const char *name, double v);

#endif /* SIL_COMMON_H_ */
