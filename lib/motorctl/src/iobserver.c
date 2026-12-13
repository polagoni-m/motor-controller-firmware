/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>

#include "motorctl/iobserver.h"

#define V_DIST_LIMIT 2.0f

void mc_iobs_init(struct mc_iobs *o, const struct mc_iobs_cfg *cfg)
{
	o->cfg = *cfg;
	o->a_e = expf(-cfg->r * cfg->ts / cfg->l);
	o->a_f = (cfg->tau_f > 0.0f) ? expf(-cfg->ts / cfg->tau_f) : 0.0f;
	mc_iobs_reset(o);
}

void mc_iobs_reset(struct mc_iobs *o)
{
	o->i_hat = 0.0f;
	o->y_hat = 0.0f;
	o->v_dist = 0.0f;
	o->corrected = false;
}

float mc_iobs_update(struct mc_iobs *o, float v_avg, float duty, float omega,
		     float ibus, bool coast)
{
	const struct mc_iobs_cfg *c = &o->cfg;

	o->corrected = false;

	if (coast) {
		/* In Hi-Z the winding current is forced to zero by the full
		 * supply voltage within ~L*I/VM (about 0.2 ms here).
		 */
		o->i_hat = 0.0f;
	} else {
		/* Exact ZOH step of L di/dt = v - R i - Ke w - v_dist. */
		const float i_ss = (v_avg - c->ke * omega - o->v_dist) / c->r;

		o->i_hat = o->a_e * o->i_hat + (1.0f - o->a_e) * i_ss;
	}

	/* Output model: bus current is d*i while driving, clipped at zero by
	 * the unidirectional amplifier, then the RC filter.
	 */
	float ib = coast ? 0.0f : duty * o->i_hat;

	if (ib < 0.0f) {
		ib = 0.0f;
	}
	o->y_hat = o->a_f * o->y_hat + (1.0f - o->a_f) * ib;

	const float ad = fabsf(duty);

	if (!coast && ad >= c->duty_min && (ibus > c->ibus_min || o->y_hat > c->ibus_min)) {
		const float innov = ibus - o->y_hat;
		const float innov_arm = innov / duty; /* y = d * i */

		o->y_hat += c->gain * innov;
		o->i_hat += c->gain * innov_arm;
		o->v_dist -= c->gain_dist * innov_arm;
		if (o->v_dist > V_DIST_LIMIT) {
			o->v_dist = V_DIST_LIMIT;
		} else if (o->v_dist < -V_DIST_LIMIT) {
			o->v_dist = -V_DIST_LIMIT;
		}
		o->corrected = true;
	}

	return o->i_hat;
}
