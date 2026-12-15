/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include "foc/foc_math.h"

float foc_wrap_pi(float x)
{
	if (x >= FOC_PI || x < -FOC_PI) {
		x = x - FOC_TWO_PI * floorf((x + FOC_PI) / FOC_TWO_PI);
	}
	/* floorf rounding can land exactly on +pi */
	if (x >= FOC_PI) {
		x -= FOC_TWO_PI;
	}
	return x;
}

float foc_wrap_2pi(float x)
{
	if (x >= FOC_TWO_PI || x < 0.0f) {
		x = x - FOC_TWO_PI * floorf(x / FOC_TWO_PI);
	}
	if (x >= FOC_TWO_PI) {
		x -= FOC_TWO_PI;
	}
	return x;
}

uint8_t foc_sector(struct foc_ab v)
{
	/* The 60 deg line is beta = sqrt3 * alpha, the 120 deg line
	 * beta = -sqrt3 * alpha; no trigonometry needed.
	 */
	const float s60 = FOC_SQRT3 * v.alpha;

	if (v.beta > 0.0f || (v.beta == 0.0f && v.alpha >= 0.0f)) {
		/* upper half plane, [0, 180) deg */
		if (v.beta < s60 || (v.alpha == 0.0f && v.beta == 0.0f)) {
			return 1U; /* [0, 60) */
		}
		if (v.beta <= -s60) {
			return 3U; /* [120, 180) */
		}
		return 2U;         /* [60, 120) */
	}
	/* lower half plane, [180, 360) deg */
	if (v.beta > s60) {
		return 4U; /* [180, 240) */
	}
	if (v.beta >= -s60) {
		return 6U; /* [300, 360) */
	}
	return 5U;         /* [240, 300) */
}

static float fmax3(float a, float b, float c)
{
	return fmaxf(a, fmaxf(b, c));
}

static float fmin3(float a, float b, float c)
{
	return fminf(a, fminf(b, c));
}

static float clamp01(float x)
{
	return (x < 0.0f) ? 0.0f : ((x > 1.0f) ? 1.0f : x);
}

int foc_svpwm(struct foc_ab v, float vdc, struct foc_svm_out *o)
{
	o->sector = foc_sector(v);
	o->clipped = false;
	if (!(vdc > 0.0f)) {
		o->da = o->db = o->dc = 0.5f;
		o->m = 0.0f;
		return -1;
	}
	o->m = sqrtf(v.alpha * v.alpha + v.beta * v.beta) * FOC_SQRT3 / vdc;

	struct foc_abc p = foc_inv_clarke(v);
	float vmax = fmax3(p.a, p.b, p.c);
	float vmin = fmin3(p.a, p.b, p.c);
	const float span = vmax - vmin;

	if (span > vdc) {
		/* outside the hexagon: scale onto its edge, keep the angle */
		const float k = vdc / span;

		p.a *= k;
		p.b *= k;
		p.c *= k;
		vmax *= k;
		vmin *= k;
		o->clipped = true;
	}
	const float v0 = -0.5f * (vmax + vmin);
	const float inv = 1.0f / vdc;

	o->da = clamp01(0.5f + (p.a + v0) * inv);
	o->db = clamp01(0.5f + (p.b + v0) * inv);
	o->dc = clamp01(0.5f + (p.c + v0) * inv);
	return 0;
}

bool foc_circle_limit_dpri(struct foc_dq *v, float vmax)
{
	bool lim = false;

	if (v->d > vmax) {
		v->d = vmax;
		lim = true;
	} else if (v->d < -vmax) {
		v->d = -vmax;
		lim = true;
	}
	const float qmax = sqrtf(fmaxf(0.0f, vmax * vmax - v->d * v->d));

	if (v->q > qmax) {
		v->q = qmax;
		lim = true;
	} else if (v->q < -qmax) {
		v->q = -qmax;
		lim = true;
	}
	return lim;
}

void foc_pll_init(struct foc_pll *p, float wn, float ts)
{
	p->kp = 2.0f * wn;
	p->ki = wn * wn;
	p->ts = ts;
	foc_pll_reset(p, 0.0f, 0.0f);
}

void foc_pll_reset(struct foc_pll *p, float theta, float omega)
{
	p->theta = foc_wrap_2pi(theta);
	p->omega = omega;
	p->integ = omega;
}

void foc_pll_step_err(struct foc_pll *p, float err)
{
	p->integ += p->ki * p->ts * err;
	p->omega = p->kp * err + p->integ;
	p->theta = foc_wrap_2pi(p->theta + p->omega * p->ts);
}
