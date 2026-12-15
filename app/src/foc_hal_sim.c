/*
 * native_sim FOC backend. Each tick (k_timer, ISR context) advances the
 * PMSM plant by exactly one PWM period and latches the ADC and encoder
 * samples, like a timer-triggered conversion at the period boundary.
 * Duty writes go to the plant's shadow registers and act from the next
 * period boundary on (see sim/plant/include/plant/pmsm.h).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/kernel.h>

#include "foc_hal.h"
#include "foc_hal_sim.h"

static struct pmsm plant;
static struct k_spinlock lock;
static foc_hal_tick_cb_t tick_cb;
static struct k_timer tick_timer;

static void tick_handler(struct k_timer *t)
{
	ARG_UNUSED(t);
	K_SPINLOCK(&lock) {
		pmsm_advance_period(&plant);
		pmsm_sample(&plant);
	}
	if (tick_cb != NULL) {
		tick_cb();
	}
}

int foc_hal_init(void)
{
	struct pmsm_params p;

	pmsm_default_params(&p);
	pmsm_init(&plant, &p);
	k_timer_init(&tick_timer, tick_handler, NULL);
	return 0;
}

int foc_hal_read(struct foc_in *in)
{
	K_SPINLOCK(&lock) {
		in->ia_raw = plant.adc_ia;
		in->ib_raw = plant.adc_ib;
		in->vdc_raw = plant.adc_vdc;
		in->enc_raw = plant.enc_raw;
	}
	return 0;
}

void foc_hal_set_pwm(const struct foc_out *out)
{
	K_SPINLOCK(&lock) {
		pmsm_set_duty(&plant, out->da, out->db, out->dc, out->enable);
	}
}

int foc_hal_tick_start(uint32_t period_us, foc_hal_tick_cb_t cb)
{
	tick_cb = cb;
	k_timer_start(&tick_timer, K_USEC(period_us), K_USEC(period_us));
	return 0;
}

const char *foc_hal_name(void)
{
	return "native_sim PMSM plant model";
}

void foc_sim_get_truth(struct foc_sim_truth *t)
{
	K_SPINLOCK(&lock) {
		double i[3];

		pmsm_phase_currents(&plant, i);
		t->t = plant.t;
		t->theta_e = pmsm_theta_e(&plant);
		t->rpm = pmsm_rpm(&plant);
		t->id = plant.id;
		t->iq = plant.iq;
		t->ia = i[0];
		t->ib = i[1];
		t->ic = i[2];
		t->te = plant.te;
		t->vdc = plant.vdc;
		t->tau_load = plant.tau_load;
		t->open = plant.open;
	}
}

void foc_sim_set_load(double tau_nm)
{
	K_SPINLOCK(&lock) {
		pmsm_set_load(&plant, tau_nm);
	}
}

void foc_sim_set_locked(bool locked)
{
	K_SPINLOCK(&lock) {
		pmsm_set_locked(&plant, locked);
	}
}

void foc_sim_set_vbat(double v)
{
	K_SPINLOCK(&lock) {
		pmsm_set_vbat(&plant, v);
	}
}

double foc_sim_vbat(void)
{
	double v = 0.0;

	K_SPINLOCK(&lock) {
		v = plant.p.vbat;
	}
	return v;
}

void foc_sim_set_encoder_frozen(bool frozen)
{
	K_SPINLOCK(&lock) {
		pmsm_set_encoder_frozen(&plant, frozen);
	}
}

void foc_sim_reset(const struct pmsm_params *p)
{
	struct pmsm_params def;

	if (p == NULL) {
		pmsm_default_params(&def);
		p = &def;
	}
	K_SPINLOCK(&lock) {
		pmsm_init(&plant, p);
	}
}
