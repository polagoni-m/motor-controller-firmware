/*
 * Sensorless rotor-angle observer: extended back-EMF estimate in the
 * estimated rotating frame plus a phase-locked loop.
 *
 * Model (stationary frame, extended EMF form, valid for Ld != Lq):
 *
 *   v = Rs i + Ld di/dt - w (Ld - Lq) J i + E_ex [-sin th, cos th]
 *   E_ex = w ((Ld - Lq) id + lambda) - (Ld - Lq) diq/dt
 *
 * with J = [[0, -1], [1, 0]]. Each sample the raw EMF over the last PWM
 * period is computed from the applied voltage (average over the period),
 * the trapezoidal mean of the two current samples and their difference,
 * rotated into the frame of the estimated angle at the middle of the
 * period and low-pass filtered there (a DC quantity in steady state, so
 * the filter adds no angle lag at constant speed). With
 * d = th - th_hat the filtered EMF is
 *
 *   e_gamma = -E sin d,  e_delta = E cos d
 *
 * and d = atan2(-e_gamma, e_delta) (for positive rotation) drives a type-2
 * PLL that outputs angle and speed.
 *
 * The observer needs back-EMF: below a minimum speed it is reported
 * invalid. Portable C11, float.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef FOC_OBSERVER_H_
#define FOC_OBSERVER_H_

#include <stdbool.h>
#include <stdint.h>

#include "foc/foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

struct foc_obs_cfg {
	float rs;          /**< [Ohm] */
	float ld, lq;      /**< [H] */
	float lambda;      /**< PM flux linkage [V s/rad electrical] */
	float ts;          /**< sample period [s] */
	float emf_lpf_hz;  /**< EMF filter bandwidth in the rotating frame */
	float pll_hz;      /**< PLL natural frequency */
	float min_speed;   /**< |w_e| [rad/s] below which the estimate is invalid */
	float lock_err;    /**< |angle error signal| [rad] counted as locked */
	uint32_t lock_count; /**< consecutive samples within lock_err to lock */
};

struct foc_obs {
	struct foc_obs_cfg cfg;
	struct foc_pll pll;
	float a;           /**< filter pole exp(-2 pi f ts) */
	float e_g, e_d;    /**< filtered EMF in the estimated frame [V] */
	float err;         /**< last PLL input [rad] */
	float theta;       /**< angle estimate at the latest sample [rad] */
	float omega;       /**< speed estimate [rad/s electrical] (PLL integrator) */
	struct foc_ab i_prev;
	bool have_prev;
	int8_t dir;        /**< expected direction of rotation (+1 / -1) */
	uint32_t good;
	bool locked;
};

void foc_obs_init(struct foc_obs *o, const struct foc_obs_cfg *cfg);

/** Restart from a known (or guessed) angle and speed. */
void foc_obs_reset(struct foc_obs *o, float theta, float omega);

/** Set the expected direction of rotation (from the command). */
static inline void foc_obs_set_dir(struct foc_obs *o, int8_t dir)
{
	o->dir = (dir < 0) ? -1 : 1;
}

/**
 * One observer step.
 * @param v_avg  voltage applied over the period that ended at this sample
 *               (stationary frame, phase-to-neutral) [V]
 * @param i      phase currents at this sample (stationary frame) [A]
 */
void foc_obs_step(struct foc_obs *o, struct foc_ab v_avg, struct foc_ab i);

/** Estimate usable: locked and above the minimum speed. */
static inline bool foc_obs_valid(const struct foc_obs *o)
{
	return o->locked && (o->omega * (float)o->dir >= o->cfg.min_speed);
}

#ifdef __cplusplus
}
#endif

#endif /* FOC_OBSERVER_H_ */
