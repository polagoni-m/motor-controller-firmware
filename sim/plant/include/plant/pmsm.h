/*
 * 3-phase PMSM + two-level inverter + sense chain, for software-in-the-loop
 * simulation of field-oriented control. Double precision, host only.
 *
 * Motor (rotor dq frame, amplitude-invariant, theta_e = pp * theta_m):
 *
 *   Ld did/dt = vd - Rs id + w_e Lq iq
 *   Lq diq/dt = vq - Rs iq - w_e Ld id - w_e lambda
 *   Te = 1.5 pp (lambda iq + (Ld - Lq) id iq)
 *   J dw_m/dt = Te - B w_m - tau_load
 *   dtheta_m/dt = w_m
 *
 * Inverter: PWM-averaged legs. With the gates on, the pole voltage of a
 * leg is (d - t_dt/T_pwm * sgn(i)) * Vdc (the classic average dead-time
 * error, sgn softened over +-i_dt_band). With the gates off, the current
 * of each phase freewheels through a diode (pole voltage 0 for i > 0,
 * Vdc for i < 0); once the current vector is below i_open the phases are
 * taken as open (currents zero). Phase voltages are the pole voltages
 * less their mean (star point). The DC bus is a source vbat behind
 * r_bat; Vdc = vbat - r_bat * i_dc with i_dc = sum(v_pole/Vdc * i).
 *
 * Timing: duties written by the firmware after a sample are applied from
 * the start of the *next* PWM period (shadow-register update), so the
 * plant sees the vector from one period after the sample to two periods
 * after it, as on an MCU whose ISR finishes within the period. A gate-off
 * write acts at the next period boundary of the model (no shadow stage).
 *
 * Sensing: two phase-current channels (a, b), linear amplifier around
 * mid-scale with a per-channel offset error, 12-bit ADC with Gaussian
 * noise, sampled at the PWM period boundary (the PWM-averaged model has no
 * ripple, so this is the mean current); DC bus through a divider;
 * incremental encoder (x4) with an unknown mounting offset, counted by a
 * 16-bit timer. Faults: encoder frozen, locked rotor.
 *
 * Integrated with classic RK4 at a fixed sub-step (default 2.5 us).
 * All parameters are generic, typical values (docs/foc.md), not data of a
 * specific motor.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef PLANT_PMSM_H_
#define PLANT_PMSM_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct pmsm_params {
	/* motor */
	double rs;        /**< phase resistance [Ohm] */
	double ld, lq;    /**< [H] */
	double lambda;    /**< PM flux linkage [V s/rad electrical] */
	int pp;           /**< pole pairs */
	double j;         /**< [kg m^2] */
	double b;         /**< viscous [N m s/rad] */
	/* inverter and supply */
	double vbat;      /**< source voltage [V] */
	double r_bat;     /**< source + wiring resistance [Ohm] */
	double t_pwm;     /**< PWM period [s] */
	double t_dead;    /**< dead time [s] */
	double i_dt_band; /**< sgn() softening for the dead-time error [A] */
	double i_open;    /**< gates off: below this |i| the phases are open [A] */
	/* sensing */
	double i_gain;    /**< amplifier [V/A] */
	double adc_vref;
	double adc_noise_lsb;
	double off_err_a, off_err_b; /**< offset errors [LSB] */
	double vdc_ratio; /**< divider output / input */
	int32_t enc_cpr;  /**< counts per mechanical revolution (x4) */
	double enc_offset; /**< mechanical angle of encoder zero vs rotor d-axis [rad] */
	/* initial state */
	double theta_m0;
	/* numerics */
	double h;
	uint32_t seed;
};

struct pmsm {
	struct pmsm_params p;
	double t;
	double id, iq, wm, thm;
	double vdc;
	/* inverter */
	double d_next[3]; /**< written by the firmware after a sample */
	double d_shadow[3]; /**< loaded at the last period boundary */
	double d_app[3];  /**< applied in the current period */
	bool en_next, en_shadow, en_app;
	bool open;        /**< gates off and currents extinguished */
	/* environment */
	double tau_load;
	bool locked;
	bool enc_frozen;
	uint16_t enc_hold;
	/* latched samples */
	uint16_t adc_ia, adc_ib, adc_vdc;
	uint16_t enc_raw;
	/* diagnostics of the last sub-step */
	double te;
	double v_ab[2];  /**< applied phase voltage (alpha, beta) */
	/* rng */
	uint64_t rng;
	bool have_spare;
	double spare;
};

void pmsm_default_params(struct pmsm_params *p);
void pmsm_init(struct pmsm *m, const struct pmsm_params *p);

/** Firmware duty write; takes effect at the next period boundary. */
void pmsm_set_duty(struct pmsm *m, double da, double db, double dc, bool enable);

/** Advance by one PWM period: apply the pending duties, integrate. */
void pmsm_advance_period(struct pmsm *m);

/** Latch ADC and encoder samples at the current time. */
void pmsm_sample(struct pmsm *m);

void pmsm_set_load(struct pmsm *m, double tau);
void pmsm_set_locked(struct pmsm *m, bool locked);
void pmsm_set_vbat(struct pmsm *m, double v);
void pmsm_set_encoder_frozen(struct pmsm *m, bool frozen);

/** True electrical angle [0, 2 pi). */
double pmsm_theta_e(const struct pmsm *m);

/** Phase currents from the dq state at the true angle. */
void pmsm_phase_currents(const struct pmsm *m, double i[3]);

static inline double pmsm_rpm(const struct pmsm *m)
{
	return m->wm * 60.0 / (2.0 * 3.14159265358979323846);
}

#ifdef __cplusplus
}
#endif

#endif /* PLANT_PMSM_H_ */
