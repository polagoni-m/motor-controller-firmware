/*
 * Armature-current observer for a supply-side (bus) current sensor.
 *
 * With slow-decay PWM the supply shunt carries the armature current only
 * while the bridge drives (fraction |d| of each period); during the brake
 * phase the current circulates through the low-side FETs and bypasses the
 * shunt. After the RC filter the ADC therefore sees approximately
 *
 *     y = LPF( max(0, d * i_a) )
 *
 * which (a) is scaled by the duty, (b) loses the sign, and (c) reads zero
 * while the motor regenerates. Dividing by d alone is ill-conditioned at
 * low duty and blind during braking, so the armature current is estimated
 * with the electrical model
 *
 *     L di/dt = v - R i - Ke w
 *
 * (exact zero-order-hold discretisation) and corrected with the bus
 * measurement whenever that measurement carries information (|d| large
 * enough and a non-trivial bus current predicted or measured). The
 * RC filter is part of the observer's output model. An integral term
 * estimates a lumped voltage error (R/Ke mismatch, FET drops) so the
 * estimate has no steady-state bias while the measurement is usable.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MOTORCTL_IOBSERVER_H_
#define MOTORCTL_IOBSERVER_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

struct mc_iobs_cfg {
	float r;        /**< armature resistance [Ohm] */
	float l;        /**< armature inductance [H] */
	float ke;       /**< back-EMF constant [V s/rad] (motor shaft) */
	float ts;       /**< update period [s] */
	float tau_f;    /**< sense filter time constant [s] */
	float gain;     /**< proportional correction gain per sample, 0..1 */
	float gain_dist; /**< integral (voltage-disturbance) gain [V/A per sample] */
	float duty_min; /**< below this |duty| the bus reading is not used */
	float ibus_min; /**< bus current [A] below which it is not used */
};

struct mc_iobs {
	struct mc_iobs_cfg cfg;
	float a_e;      /**< exp(-R ts / L) */
	float a_f;      /**< exp(-ts / tau_f) */
	float i_hat;    /**< armature current estimate [A] */
	float y_hat;    /**< predicted filtered bus current [A] */
	float v_dist;   /**< lumped model-error voltage estimate [V] */
	bool corrected; /**< last update used the measurement */
};

void mc_iobs_init(struct mc_iobs *o, const struct mc_iobs_cfg *cfg);
void mc_iobs_reset(struct mc_iobs *o);

/**
 * Advance the observer by one sample.
 *
 * @param v_avg   average terminal voltage applied over the last period [V]
 * @param duty    signed duty applied over the last period (v_avg / VM)
 * @param omega   motor shaft speed [rad/s]
 * @param ibus    measured (filtered) bus current [A]
 * @param coast   bridge was in coast (Hi-Z) over the last period
 * @return armature current estimate [A]
 */
float mc_iobs_update(struct mc_iobs *o, float v_avg, float duty, float omega,
		     float ibus, bool coast);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTL_IOBSERVER_H_ */
