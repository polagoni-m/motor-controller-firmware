/*
 * Brushed DC motor + DRV8871 bridge + sense chain, for software-in-the-loop
 * simulation. Double precision, host only.
 *
 *   L di/dt = v - R i - Ke w
 *   J dw/dt = Kt i - b w - tc * tanh(w / w_s) - tau_load
 *   d(theta)/dt = w
 *
 * integrated with classic RK4 at a fixed sub-step (default 5 us, about
 * 1/100 of the electrical time constant). The bridge is modelled with
 * PWM-averaged terminal voltage (switching ripple is not simulated), the
 * DRV8871 I_TRIP current regulation, and diode freewheeling in coast.
 *
 * The sense chain mirrors the dc-motor-driver board: supply-side shunt,
 * unidirectional 1 V/A amplifier with offset, first-order RC filter,
 * 12-bit ADC with Gaussian noise; VM through a resistive divider; a
 * quadrature encoder on the motor shaft counted by a wrapping timer.
 *
 * All parameters are nominal assumptions, not measurements.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef PLANT_DC_MOTOR_H_
#define PLANT_DC_MOTOR_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct plant_params {
	/* motor (motor-shaft quantities) */
	double r_motor;  /**< winding resistance [Ohm] */
	double r_bridge; /**< DRV8871 high + low side Rds(on) [Ohm] */
	double l;        /**< [H] */
	double ke;       /**< [V s/rad] */
	double kt;       /**< [N m/A] */
	double j;        /**< [kg m^2], rotor + reflected gearbox/load */
	double b;        /**< viscous [N m s/rad] */
	double tc;       /**< Coulomb friction [N m] */
	double w_s;      /**< Coulomb smoothing speed [rad/s] */
	double gear_ratio;
	/* supply and bridge */
	double vm;       /**< supply [V] */
	double v_diode;  /**< body-diode drop in coast [V] */
	double i_trip;   /**< DRV8871 current regulation threshold [A] */
	double act_delay; /**< PWM update latency after a write [s] */
	/* sensing */
	double isense_gain;     /**< [V/A] */
	double isense_offset_v; /**< amplifier output offset [V] */
	double isense_tau;      /**< RC filter time constant [s] */
	double adc_vref;
	uint16_t adc_full_scale;
	double adc_noise_lsb;   /**< Gaussian noise sigma [LSB] */
	double vdiv_ratio;      /**< VM divider output / input */
	int32_t enc_cpr;        /**< quadrature counts per motor rev */
	uint32_t enc_modulus;   /**< counter wrap */
	/* numerics */
	double h;               /**< RK4 sub-step [s] */
	uint32_t seed;
};

struct plant {
	struct plant_params p;
	/* state */
	double t;
	double i;
	double w;
	double theta;
	double v_isense; /**< filtered sense voltage at the ADC pin */
	/* bridge */
	double in1, in2;
	double pend_in1, pend_in2;
	double pend_t;
	bool pending;
	/* environment */
	double tau_load;
	bool locked;
	/* last sub-step diagnostics */
	double v_term;  /**< average terminal voltage */
	double i_bus;   /**< true average supply current */
	bool itrip_active;
	/* latched samples */
	uint16_t adc_isense;
	uint16_t adc_vm;
	uint32_t enc_raw;
	/* rng */
	uint64_t rng;
	bool have_spare;
	double spare;
};

/** Nominal parameters (see docs/design.md for where they come from). */
void plant_default_params(struct plant_params *p);

void plant_init(struct plant *pl, const struct plant_params *p);

/** Write new IN1/IN2 duties; they take effect act_delay later. */
void plant_set_bridge(struct plant *pl, double in1, double in2);

/** Integrate the model forward by dt seconds. */
void plant_advance(struct plant *pl, double dt);

/** Latch ADC and encoder readings at the current time. */
void plant_sample(struct plant *pl);

void plant_set_load(struct plant *pl, double tau_load);
void plant_set_locked(struct plant *pl, bool locked);
void plant_set_vm(struct plant *pl, double vm);

static inline double plant_output_rpm(const struct plant *pl)
{
	return pl->w * 60.0 / (2.0 * 3.14159265358979323846 * pl->p.gear_ratio);
}

#ifdef __cplusplus
}
#endif

#endif /* PLANT_DC_MOTOR_H_ */
