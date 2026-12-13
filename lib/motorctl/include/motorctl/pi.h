/*
 * Discrete PI controller with output saturation and selectable anti-windup.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MOTORCTL_PI_H_
#define MOTORCTL_PI_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Anti-windup strategy. */
enum mc_aw_mode {
	/** No anti-windup (kept only as a baseline for comparison). */
	MC_AW_NONE = 0,
	/** Conditional integration: freeze the integrator while the output is
	 *  saturated and the error would push it further into saturation. */
	MC_AW_CLAMP,
	/** Back-calculation: feed (u_sat - u_unsat) * k_aw back into the
	 *  integrator (Astrom & Hagglund). */
	MC_AW_BACKCALC,
};

struct mc_pi_cfg {
	float kp;      /**< proportional gain [out/in] */
	float ki;      /**< integral gain [out/(in*s)] */
	float ts;      /**< sample period [s] */
	float out_min; /**< lower output limit */
	float out_max; /**< upper output limit */
	float k_aw;    /**< back-calculation gain [1/s]; 0 selects ki/kp */
	enum mc_aw_mode aw;
	/** Setpoint weight b of the proportional path, u = kp*(b*r - y) + I.
	 *  b < 1 reduces overshoot to reference steps without changing the
	 *  disturbance response; 0 (unset) is treated as 1. */
	float b_sp;
};

struct mc_pi {
	struct mc_pi_cfg cfg;
	float integ;      /**< integrator state, in output units */
	float out;        /**< last (saturated) output */
	bool saturated;   /**< last output was clipped */
};

/** Initialise a controller and reset its state. */
void mc_pi_init(struct mc_pi *pi, const struct mc_pi_cfg *cfg);

/** Reset the integrator to @p integ0 (bumpless start). */
void mc_pi_reset(struct mc_pi *pi, float integ0);

/** Change output limits at run time (e.g. when the bus voltage changes). */
void mc_pi_set_limits(struct mc_pi *pi, float out_min, float out_max);

/**
 * Run one controller step.
 *
 * u = sat(kp*(b*ref - meas) + I + ff), with I integrating ki*(ref - meas)
 * after the output is computed (forward-Euler, so the step is causal).
 *
 * @param ref  reference
 * @param meas measurement
 * @param ff   feed-forward term added before saturation
 * @return saturated output
 */
float mc_pi_step(struct mc_pi *pi, float ref, float meas, float ff);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTL_PI_H_ */
