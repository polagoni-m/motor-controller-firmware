/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include "plant/dc_motor.h"

#define TWO_PI 6.28318530717958647692

void plant_default_params(struct plant_params *p)
{
	memset(p, 0, sizeof(*p));
	p->r_motor = 2.1;
	p->r_bridge = 0.57;
	p->l = 1.5e-3;
	p->ke = 0.0112;
	p->kt = 0.0112;
	p->j = 1.5e-6;
	p->b = 1.2e-6;
	p->tc = 1.0e-3;
	p->w_s = 5.0;
	p->gear_ratio = 47.0;
	p->vm = 12.0;
	p->v_diode = 0.7;
	p->i_trip = 2.13;
	p->act_delay = 50e-6;
	p->isense_gain = 1.0;
	p->isense_offset_v = 0.012;
	p->isense_tau = 1.0e3 * 100e-9;
	p->adc_vref = 3.3;
	p->adc_full_scale = 4095U;
	p->adc_noise_lsb = 1.0;
	p->vdiv_ratio = 22.0 / 122.0;
	p->enc_cpr = 48;
	p->enc_modulus = 65520U;
	p->h = 5e-6;
	p->seed = 12345U;
}

void plant_init(struct plant *pl, const struct plant_params *p)
{
	memset(pl, 0, sizeof(*pl));
	pl->p = *p;
	pl->v_isense = p->isense_offset_v;
	pl->rng = (uint64_t)p->seed * 0x9E3779B97F4A7C15ULL + 1U;
	plant_sample(pl);
}

void plant_set_bridge(struct plant *pl, double in1, double in2)
{
	pl->pend_in1 = in1;
	pl->pend_in2 = in2;
	pl->pend_t = pl->t + pl->p.act_delay;
	pl->pending = true;
}

void plant_set_load(struct plant *pl, double tau_load)
{
	pl->tau_load = tau_load;
}

void plant_set_locked(struct plant *pl, bool locked)
{
	pl->locked = locked;
	if (locked) {
		pl->w = 0.0;
	}
}

void plant_set_vm(struct plant *pl, double vm)
{
	pl->p.vm = vm;
}

/* Bridge state frozen over one sub-step. */
struct bridge_eval {
	double v_drive;  /**< VM * (fwd - rev) fraction, after I_TRIP */
	double drive;    /**< signed drive fraction */
	double coast;    /**< coast fraction */
	double v_coast;  /**< terminal voltage while coasting with current */
	bool zero_coast; /**< coasting with zero current: open circuit */
};

static struct bridge_eval eval_bridge(struct plant *pl)
{
	struct bridge_eval e;
	const double d1 = pl->in1;
	const double d2 = pl->in2;
	const double fwd = fmax(0.0, d1 - d2);
	const double rev = fmax(0.0, d2 - d1);

	e.drive = fwd - rev;
	e.coast = 1.0 - fmax(d1, d2);
	if (e.coast < 0.0) {
		e.coast = 0.0;
	}

	/* DRV8871 current regulation: above I_TRIP the drive phase is
	 * replaced by brake (slow decay) until the current falls.
	 */
	pl->itrip_active = false;
	if (fabs(pl->i) >= pl->p.i_trip && e.drive * pl->i > 0.0) {
		e.drive = 0.0;
		pl->itrip_active = true;
	}
	e.v_drive = pl->p.vm * e.drive;

	e.zero_coast = (fabs(pl->i) < 1e-9);
	e.v_coast = e.zero_coast ? 0.0 : -copysign(pl->p.vm + 2.0 * pl->p.v_diode, pl->i);
	return e;
}

struct xstate {
	double i, w, th, vf;
};

static double terminal_voltage(const struct plant *pl, const struct bridge_eval *e, double w)
{
	/* Coast with zero current: that fraction of the period sees no
	 * current, i.e. contributes the back-EMF itself.
	 */
	const double vc = e->zero_coast ? pl->p.ke * w : e->v_coast;

	return e->v_drive + e->coast * vc;
}

static double bus_current(const struct bridge_eval *e, double i)
{
	return e->drive * i - e->coast * fabs(i);
}

static struct xstate deriv(const struct plant *pl, const struct bridge_eval *e,
			   const struct xstate *x)
{
	const struct plant_params *p = &pl->p;
	struct xstate d;
	const double r = p->r_motor + p->r_bridge;
	const double v = terminal_voltage(pl, e, x->w);

	d.i = (v - r * x->i - p->ke * x->w) / p->l;
	if (pl->locked) {
		d.w = 0.0;
		d.th = 0.0;
	} else {
		d.w = (p->kt * x->i - p->b * x->w - p->tc * tanh(x->w / p->w_s) - pl->tau_load) /
		      p->j;
		d.th = x->w;
	}
	const double ib = bus_current(e, x->i);
	const double v_ina = p->isense_gain * fmax(0.0, ib) + p->isense_offset_v;

	d.vf = (v_ina - x->vf) / p->isense_tau;
	return d;
}

static void axpy(struct xstate *out, const struct xstate *x, double a, const struct xstate *k)
{
	out->i = x->i + a * k->i;
	out->w = x->w + a * k->w;
	out->th = x->th + a * k->th;
	out->vf = x->vf + a * k->vf;
}

static void substep(struct plant *pl, double h)
{
	const struct bridge_eval e = eval_bridge(pl);
	const bool full_open = (e.coast >= 1.0) && e.zero_coast;
	struct xstate x = {pl->i, pl->w, pl->theta, pl->v_isense};
	struct xstate k1, k2, k3, k4, tmp;

	k1 = deriv(pl, &e, &x);
	axpy(&tmp, &x, h / 2.0, &k1);
	k2 = deriv(pl, &e, &tmp);
	axpy(&tmp, &x, h / 2.0, &k2);
	k3 = deriv(pl, &e, &tmp);
	axpy(&tmp, &x, h, &k3);
	k4 = deriv(pl, &e, &tmp);

	double i_new = x.i + h / 6.0 * (k1.i + 2.0 * k2.i + 2.0 * k3.i + k4.i);

	if (full_open) {
		/* Open circuit (assumes |Ke w| < VM + 2 Vd, true here). */
		i_new = 0.0;
	} else if (e.coast > 0.0 && !e.zero_coast && (i_new * x.i) < 0.0) {
		/* Freewheel current decays to zero and stops there. */
		i_new = 0.0;
	}

	pl->v_term = terminal_voltage(pl, &e, x.w);
	pl->i_bus = bus_current(&e, x.i);
	pl->i = i_new;
	pl->w = pl->locked ? 0.0 : x.w + h / 6.0 * (k1.w + 2.0 * k2.w + 2.0 * k3.w + k4.w);
	pl->theta = x.th + h / 6.0 * (k1.th + 2.0 * k2.th + 2.0 * k3.th + k4.th);
	pl->v_isense = x.vf + h / 6.0 * (k1.vf + 2.0 * k2.vf + 2.0 * k3.vf + k4.vf);
	pl->t += h;
}

void plant_advance(struct plant *pl, double dt)
{
	const double t_end = pl->t + dt;
	const double eps = 1e-12;

	while (pl->t < t_end - eps) {
		double h = fmin(pl->p.h, t_end - pl->t);

		if (pl->pending) {
			if (pl->pend_t <= pl->t + eps) {
				pl->in1 = pl->pend_in1;
				pl->in2 = pl->pend_in2;
				pl->pending = false;
			} else {
				h = fmin(h, pl->pend_t - pl->t);
			}
		}
		substep(pl, h);
	}
	if (pl->pending && pl->pend_t <= pl->t + eps) {
		pl->in1 = pl->pend_in1;
		pl->in2 = pl->pend_in2;
		pl->pending = false;
	}
}

/* xorshift64* + Box-Muller: deterministic noise for repeatable runs. */
static double urand(struct plant *pl)
{
	pl->rng ^= pl->rng >> 12;
	pl->rng ^= pl->rng << 25;
	pl->rng ^= pl->rng >> 27;
	const uint64_t r = pl->rng * 0x2545F4914F6CDD1DULL;

	return ((double)(r >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

static double grand(struct plant *pl)
{
	if (pl->have_spare) {
		pl->have_spare = false;
		return pl->spare;
	}
	const double u1 = urand(pl);
	const double u2 = urand(pl);
	const double mag = sqrt(-2.0 * log(u1));

	pl->spare = mag * sin(TWO_PI * u2);
	pl->have_spare = true;
	return mag * cos(TWO_PI * u2);
}

static uint16_t adc_convert(struct plant *pl, double v_pin)
{
	const struct plant_params *p = &pl->p;
	double code = v_pin / p->adc_vref * (double)p->adc_full_scale;

	if (p->adc_noise_lsb > 0.0) {
		code += p->adc_noise_lsb * grand(pl);
	}
	code = floor(code + 0.5);
	if (code < 0.0) {
		code = 0.0;
	} else if (code > (double)p->adc_full_scale) {
		code = (double)p->adc_full_scale;
	}
	return (uint16_t)code;
}

void plant_sample(struct plant *pl)
{
	const struct plant_params *p = &pl->p;

	pl->adc_isense = adc_convert(pl, pl->v_isense);
	pl->adc_vm = adc_convert(pl, p->vm * p->vdiv_ratio);

	const double counts = floor(pl->theta / TWO_PI * (double)p->enc_cpr);
	const double m = (double)p->enc_modulus;
	double wrapped = fmod(counts, m);

	if (wrapped < 0.0) {
		wrapped += m;
	}
	pl->enc_raw = (uint32_t)wrapped;
}
