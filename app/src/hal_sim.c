/*
 * native_sim backend. Each control tick (k_timer, ISR context) advances
 * the plant by exactly one period and latches the "hardware" samples,
 * like a timer-triggered ADC conversion. Bridge writes take effect after
 * the plant's actuation delay, like preloaded PWM compare registers.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/kernel.h>

#include "hal.h"
#include "hal_sim.h"

static struct plant plant;
static struct k_spinlock lock;
static hal_tick_cb_t tick_cb;
static double period_s;
static struct k_timer tick_timer;

static void tick_handler(struct k_timer *t)
{
	ARG_UNUSED(t);
	K_SPINLOCK(&lock) {
		plant_advance(&plant, period_s);
		plant_sample(&plant);
	}
	if (tick_cb != NULL) {
		tick_cb();
	}
}

int hal_init(void)
{
	struct plant_params p;

	plant_default_params(&p);
	plant_init(&plant, &p);
	k_timer_init(&tick_timer, tick_handler, NULL);
	return 0;
}

int hal_read_adc(struct hal_sample *s)
{
	K_SPINLOCK(&lock) {
		s->isense_raw = plant.adc_isense;
		s->vm_raw = plant.adc_vm;
	}
	return 0;
}

uint32_t hal_read_encoder(void)
{
	uint32_t v = 0U;

	K_SPINLOCK(&lock) {
		v = plant.enc_raw;
	}
	return v;
}

void hal_set_bridge(const struct mc_bridge_out *out)
{
	K_SPINLOCK(&lock) {
		plant_set_bridge(&plant, out->in1, out->in2);
	}
}

int hal_tick_start(uint32_t period_us, hal_tick_cb_t cb)
{
	tick_cb = cb;
	period_s = (double)period_us * 1e-6;
	k_timer_start(&tick_timer, K_USEC(period_us), K_USEC(period_us));
	return 0;
}

const char *hal_name(void)
{
#ifdef CONFIG_BOARD_NATIVE_SIM
	return "native_sim plant model";
#else
	return "plant model";
#endif
}

void sim_get_truth(struct sim_truth *t)
{
	K_SPINLOCK(&lock) {
		t->t = plant.t;
		t->i = plant.i;
		t->w = plant.w;
		t->rpm_out = plant_output_rpm(&plant);
		t->i_bus = plant.i_bus;
		t->v_term = plant.v_term;
		t->vm = plant.p.vm;
		t->tau_load = plant.tau_load;
		t->itrip = plant.itrip_active;
	}
}

void sim_set_load(double tau_load_nm)
{
	K_SPINLOCK(&lock) {
		plant_set_load(&plant, tau_load_nm);
	}
}

void sim_set_locked(bool locked)
{
	K_SPINLOCK(&lock) {
		plant_set_locked(&plant, locked);
	}
}

void sim_set_vm(double vm)
{
	K_SPINLOCK(&lock) {
		plant_set_vm(&plant, vm);
	}
}

void sim_reset(const struct plant_params *p)
{
	struct plant_params def;

	if (p == NULL) {
		plant_default_params(&def);
		p = &def;
	}
	K_SPINLOCK(&lock) {
		plant_init(&plant, p);
	}
}
