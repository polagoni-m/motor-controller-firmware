/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include "foc/foc_observer.h"

void foc_obs_init(struct foc_obs *o, const struct foc_obs_cfg *cfg)
{
	o->cfg = *cfg;
	o->a = expf(-FOC_TWO_PI * cfg->emf_lpf_hz * cfg->ts);
	foc_pll_init(&o->pll, FOC_TWO_PI * cfg->pll_hz, cfg->ts);
	o->dir = 1;
	foc_obs_reset(o, 0.0f, 0.0f);
}

void foc_obs_reset(struct foc_obs *o, float theta, float omega)
{
	foc_pll_reset(&o->pll, theta, omega);
	o->theta = o->pll.theta;
	o->omega = omega;
	o->e_g = 0.0f;
	o->e_d = 0.0f;
	o->err = 0.0f;
	o->have_prev = false;
	o->good = 0U;
	o->locked = false;
}

void foc_obs_step(struct foc_obs *o, struct foc_ab v_avg, struct foc_ab i)
{
	const struct foc_obs_cfg *c = &o->cfg;

	if (!o->have_prev) {
		o->i_prev = i;
		o->have_prev = true;
		return;
	}

	/* raw extended EMF over the last period (stationary frame) */
	const float inv_ts = 1.0f / c->ts;
	const struct foc_ab im = {0.5f * (i.alpha + o->i_prev.alpha),
				  0.5f * (i.beta + o->i_prev.beta)};
	const float w = o->pll.omega;
	const float dl = (c->ld - c->lq) * w;
	const float ea = v_avg.alpha - c->rs * im.alpha -
			 c->ld * (i.alpha - o->i_prev.alpha) * inv_ts - dl * im.beta;
	const float eb = v_avg.beta - c->rs * im.beta -
			 c->ld * (i.beta - o->i_prev.beta) * inv_ts + dl * im.alpha;

	o->i_prev = i;

	/* into the estimated frame at the middle of the period */
	const float th_mid = o->pll.theta - 0.5f * w * c->ts;
	const float s = sinf(th_mid);
	const float co = cosf(th_mid);
	const float eg = ea * co + eb * s;
	const float ed = -ea * s + eb * co;

	o->e_g = o->a * o->e_g + (1.0f - o->a) * eg;
	o->e_d = o->a * o->e_d + (1.0f - o->a) * ed;

	const float err = (o->dir > 0) ? atan2f(-o->e_g, o->e_d) : atan2f(o->e_g, -o->e_d);

	o->err = err;
	/* pll.theta is the prediction for this sample: report it, then let the
	 * PLL correct and predict the next sample.
	 */
	o->theta = o->pll.theta;
	foc_pll_step_err(&o->pll, err);
	o->omega = o->pll.integ;

	const bool fast = (o->omega * (float)o->dir >= c->min_speed);
	const float ae = fabsf(err);

	if (fast && ae < c->lock_err) {
		if (o->good < c->lock_count) {
			o->good++;
		}
		if (o->good >= c->lock_count) {
			o->locked = true;
		}
	} else if (!fast || ae > 2.0f * c->lock_err) {
		/* lost: below the usable speed or a large angle error */
		o->good = 0U;
		o->locked = false;
	}
}
