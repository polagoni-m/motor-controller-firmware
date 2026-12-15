/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include "plant/pmsm.h"

#define TWO_PI 6.28318530717958647692
#define SQRT3 1.73205080756887729353

void pmsm_default_params(struct pmsm_params *p)
{
	memset(p, 0, sizeof(*p));
	/* Generic small 4-pole inner-rotor PMSM for an 18 V (5S Li-ion) bus,
	 * typical datasheet-style values (docs/foc.md, "Plant parameters").
	 * The plant's Lq differs from Ld (mild saliency); the firmware uses
	 * the same nominal values.
	 */
	p->rs = 0.035;
	p->ld = 45e-6;
	p->lq = 55e-6;
	p->lambda = 3.2e-3;
	p->pp = 2;
	p->j = 1.2e-5;
	p->b = 8e-6;

	p->vbat = 18.0;
	p->r_bat = 0.03;
	p->t_pwm = 50e-6;
	p->t_dead = 500e-9;
	p->i_dt_band = 0.5;
	p->i_open = 1.0;

	p->i_gain = 0.033;
	p->adc_vref = 3.3;
	p->adc_noise_lsb = 1.5;
	p->off_err_a = 6.0;
	p->off_err_b = -4.0;
	p->vdc_ratio = 1.0 / 11.0;
	p->enc_cpr = 4096;
	p->enc_offset = 0.83;
	p->theta_m0 = 2.1;

	p->h = 2.5e-6;
	p->seed = 4242U;
}

static double urand(struct pmsm *m)
{
	m->rng ^= m->rng >> 12;
	m->rng ^= m->rng << 25;
	m->rng ^= m->rng >> 27;
	const uint64_t r = m->rng * 0x2545F4914F6CDD1DULL;

	return ((double)(r >> 11) + 0.5) * (1.0 / 9007199254740992.0);
}

static double grand(struct pmsm *m)
{
	if (m->have_spare) {
		m->have_spare = false;
		return m->spare;
	}
	const double u1 = urand(m);
	const double u2 = urand(m);
	const double r = sqrt(-2.0 * log(u1));

	m->spare = r * sin(TWO_PI * u2);
	m->have_spare = true;
	return r * cos(TWO_PI * u2);
}

void pmsm_init(struct pmsm *m, const struct pmsm_params *p)
{
	memset(m, 0, sizeof(*m));
	m->p = *p;
	m->thm = p->theta_m0;
	m->vdc = p->vbat;
	m->open = true;
	for (int k = 0; k < 3; k++) {
		m->d_next[k] = 0.5;
		m->d_shadow[k] = 0.5;
		m->d_app[k] = 0.5;
	}
	m->rng = (uint64_t)p->seed * 0x9E3779B97F4A7C15ULL + 1U;
	pmsm_sample(m);
}

void pmsm_set_duty(struct pmsm *m, double da, double db, double dc, bool enable)
{
	m->d_next[0] = da;
	m->d_next[1] = db;
	m->d_next[2] = dc;
	m->en_next = enable;
}

void pmsm_set_load(struct pmsm *m, double tau)
{
	m->tau_load = tau;
}

void pmsm_set_locked(struct pmsm *m, bool locked)
{
	m->locked = locked;
	if (locked) {
		m->wm = 0.0;
	}
}

void pmsm_set_vbat(struct pmsm *m, double v)
{
	m->p.vbat = v;
}

void pmsm_set_encoder_frozen(struct pmsm *m, bool frozen)
{
	if (frozen && !m->enc_frozen) {
		m->enc_hold = m->enc_raw;
	}
	m->enc_frozen = frozen;
}

double pmsm_theta_e(const struct pmsm *m)
{
	const double th = fmod((double)m->p.pp * m->thm, TWO_PI);

	return (th < 0.0) ? th + TWO_PI : th;
}

static void dq_to_abc(double id, double iq, double th, double i[3])
{
	const double c = cos(th), s = sin(th);
	const double ia = id * c - iq * s;
	const double ib = id * s + iq * c;

	i[0] = ia;
	i[1] = -0.5 * ia + 0.5 * SQRT3 * ib;
	i[2] = -0.5 * ia - 0.5 * SQRT3 * ib;
}

void pmsm_phase_currents(const struct pmsm *m, double i[3])
{
	dq_to_abc(m->id, m->iq, (double)m->p.pp * m->thm, i);
}

struct xs {
	double id, iq, wm, thm;
};

static double soft(double x, double band)
{
	const double y = x / band;

	return (y > 1.0) ? 1.0 : ((y < -1.0) ? -1.0 : y);
}

static struct xs deriv(struct pmsm *m, const struct xs *x, bool store)
{
	const struct pmsm_params *p = &m->p;
	const double th = (double)p->pp * x->thm;
	const double we = (double)p->pp * x->wm;
	double i[3], f[3];
	struct xs d = {0};

	dq_to_abc(x->id, x->iq, th, i);
	const double kdt = p->t_dead / p->t_pwm;

	for (int k = 0; k < 3; k++) {
		if (m->en_app) {
			f[k] = m->d_app[k] - kdt * soft(i[k], p->i_dt_band);
			f[k] = (f[k] < 0.0) ? 0.0 : ((f[k] > 1.0) ? 1.0 : f[k]);
		} else {
			/* diode freewheeling: low side for i > 0, high side for i < 0 */
			f[k] = 0.5 * (1.0 - soft(i[k], p->i_dt_band));
		}
	}
	const double idc = f[0] * i[0] + f[1] * i[1] + f[2] * i[2];
	const double vdc = p->vbat - p->r_bat * idc;
	const double mean = (f[0] + f[1] + f[2]) / 3.0;
	const double va = (f[0] - mean) * vdc;
	const double vb = (f[1] - mean) * vdc;
	const double vc = (f[2] - mean) * vdc;
	const double val = (2.0 * va - vb - vc) / 3.0;
	const double vbe = (vb - vc) / SQRT3;
	const double c = cos(th), s = sin(th);
	const double vd = val * c + vbe * s;
	const double vq = -val * s + vbe * c;

	if (!m->en_app && m->open) {
		d.id = 0.0;
		d.iq = 0.0;
	} else {
		d.id = (vd - p->rs * x->id + we * p->lq * x->iq) / p->ld;
		d.iq = (vq - p->rs * x->iq - we * p->ld * x->id - we * p->lambda) / p->lq;
	}
	const double te = 1.5 * (double)p->pp * (p->lambda * x->iq + (p->ld - p->lq) * x->id * x->iq);

	if (m->locked) {
		d.wm = 0.0;
		d.thm = 0.0;
	} else {
		d.wm = (te - p->b * x->wm - m->tau_load) / p->j;
		d.thm = x->wm;
	}
	if (store) {
		m->te = te;
		m->vdc = vdc;
		m->v_ab[0] = val;
		m->v_ab[1] = vbe;
	}
	return d;
}

static struct xs axpy(const struct xs *x, double a, const struct xs *k)
{
	struct xs o = {x->id + a * k->id, x->iq + a * k->iq, x->wm + a * k->wm,
		       x->thm + a * k->thm};

	return o;
}

static void substep(struct pmsm *m, double h)
{
	const struct xs x = {m->id, m->iq, m->wm, m->thm};
	const struct xs k1 = deriv(m, &x, true);
	const struct xs x2 = axpy(&x, h / 2.0, &k1);
	const struct xs k2 = deriv(m, &x2, false);
	const struct xs x3 = axpy(&x, h / 2.0, &k2);
	const struct xs k3 = deriv(m, &x3, false);
	const struct xs x4 = axpy(&x, h, &k3);
	const struct xs k4 = deriv(m, &x4, false);

	m->id += h / 6.0 * (k1.id + 2.0 * k2.id + 2.0 * k3.id + k4.id);
	m->iq += h / 6.0 * (k1.iq + 2.0 * k2.iq + 2.0 * k3.iq + k4.iq);
	m->wm += h / 6.0 * (k1.wm + 2.0 * k2.wm + 2.0 * k3.wm + k4.wm);
	m->thm += h / 6.0 * (k1.thm + 2.0 * k2.thm + 2.0 * k3.thm + k4.thm);
	if (m->locked) {
		m->wm = 0.0;
	}
	if (!m->en_app && !m->open && hypot(m->id, m->iq) < m->p.i_open) {
		/* the diodes have extinguished the currents: open circuit
		 * (assumes the line back-EMF stays below Vdc, i.e. no
		 * rectification; true below the no-load speed)
		 */
		m->open = true;
		m->id = 0.0;
		m->iq = 0.0;
	}
	m->t += h;
}

void pmsm_advance_period(struct pmsm *m)
{
	/* A write after sample k-1 (at t[k-1] plus compute time) misses the
	 * update event at t[k-1]; it is loaded at t[k] and applied over
	 * [t[k], t[k+1]]. This call integrates [t[k-1], t[k]].
	 */
	for (int k = 0; k < 3; k++) {
		m->d_app[k] = m->d_shadow[k];
		m->d_shadow[k] = m->d_next[k];
	}
	/* switching on goes through the shadow registers like the duties;
	 * switching off (MOE cleared, or a break input) acts at once
	 */
	m->en_app = m->en_next ? m->en_shadow : false;
	m->en_shadow = m->en_next;
	if (m->en_app) {
		m->open = false;
	}
	const int n = (int)(m->p.t_pwm / m->p.h + 0.5);

	for (int k = 0; k < n; k++) {
		substep(m, m->p.t_pwm / (double)n);
	}
}

static uint16_t adc(struct pmsm *m, double v_pin)
{
	double code = v_pin / m->p.adc_vref * 4096.0 + m->p.adc_noise_lsb * grand(m);

	code = floor(code + 0.5);
	if (code < 0.0) {
		code = 0.0;
	}
	if (code > 4095.0) {
		code = 4095.0;
	}
	return (uint16_t)code;
}

void pmsm_sample(struct pmsm *m)
{
	const struct pmsm_params *p = &m->p;
	double i[3];
	const double lsb = p->adc_vref / 4096.0;

	pmsm_phase_currents(m, i);
	m->adc_ia = adc(m, 0.5 * p->adc_vref + p->off_err_a * lsb + p->i_gain * i[0]);
	m->adc_ib = adc(m, 0.5 * p->adc_vref + p->off_err_b * lsb + p->i_gain * i[1]);
	m->adc_vdc = adc(m, m->vdc * p->vdc_ratio);

	const double cnt = floor((m->thm - p->enc_offset) * (double)p->enc_cpr / TWO_PI);
	const int64_t c64 = (int64_t)cnt;

	m->enc_raw = m->enc_frozen ? m->enc_hold : (uint16_t)((uint64_t)c64 & 0xFFFFU);
}
