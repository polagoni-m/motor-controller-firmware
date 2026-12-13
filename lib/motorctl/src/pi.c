/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include "motorctl/pi.h"

static float clampf(float x, float lo, float hi)
{
	return (x < lo) ? lo : ((x > hi) ? hi : x);
}

void mc_pi_init(struct mc_pi *pi, const struct mc_pi_cfg *cfg)
{
	pi->cfg = *cfg;
	if (pi->cfg.aw == MC_AW_BACKCALC && pi->cfg.k_aw <= 0.0f && pi->cfg.kp > 0.0f) {
		/* Tracking time constant Tt = Ti = kp/ki is the usual PI choice. */
		pi->cfg.k_aw = pi->cfg.ki / pi->cfg.kp;
	}
	if (pi->cfg.b_sp <= 0.0f) {
		pi->cfg.b_sp = 1.0f;
	}
	mc_pi_reset(pi, 0.0f);
}

void mc_pi_reset(struct mc_pi *pi, float integ0)
{
	pi->integ = clampf(integ0, pi->cfg.out_min, pi->cfg.out_max);
	pi->out = pi->integ;
	pi->saturated = false;
}

void mc_pi_set_limits(struct mc_pi *pi, float out_min, float out_max)
{
	pi->cfg.out_min = out_min;
	pi->cfg.out_max = out_max;
}

float mc_pi_step(struct mc_pi *pi, float ref, float meas, float ff)
{
	const struct mc_pi_cfg *c = &pi->cfg;
	const float e = ref - meas;
	const float v = c->kp * (c->b_sp * ref - meas) + pi->integ + ff;
	const float u = clampf(v, c->out_min, c->out_max);

	pi->saturated = (u != v);

	switch (c->aw) {
	case MC_AW_NONE:
		pi->integ += c->ts * c->ki * e;
		break;
	case MC_AW_CLAMP:
		/* Integrate unless saturated and the error pushes further out. */
		if (!pi->saturated || (v > c->out_max && e < 0.0f) ||
		    (v < c->out_min && e > 0.0f)) {
			pi->integ += c->ts * c->ki * e;
		}
		break;
	case MC_AW_BACKCALC:
	default:
		pi->integ += c->ts * (c->ki * e + c->k_aw * (u - v));
		break;
	}

	/* No hard clamp on the integrator: with setpoint weighting or a
	 * feed-forward term its steady-state value legitimately lies outside
	 * the output range. Back-calculation / conditional integration bound it.
	 */
	pi->out = u;
	return u;
}
