/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include "motorctl/encoder.h"

#define TWO_PI_F 6.28318530718f

void mc_enc_init(struct mc_enc *e, const struct mc_enc_cfg *cfg)
{
	e->cfg = *cfg;
	if (e->cfg.window == 0U) {
		e->cfg.window = 1U;
	} else if (e->cfg.window > MC_ENC_MAX_WINDOW) {
		e->cfg.window = MC_ENC_MAX_WINDOW;
	}
	mc_enc_reset(e);
}

void mc_enc_reset(struct mc_enc *e)
{
	for (int i = 0; i < MC_ENC_MAX_WINDOW; i++) {
		e->hist[i] = 0;
	}
	e->idx = 0U;
	e->filled = 0U;
	e->pos = 0;
	e->last_raw = 0U;
	e->primed = false;
	e->omega_motor = 0.0f;
}

int32_t mc_enc_delta(const struct mc_enc_cfg *cfg, uint32_t prev, uint32_t now)
{
	const uint32_t m = cfg->counter_modulus;

	if (m == 0U) {
		return (int32_t)(now - prev);
	}
	uint32_t d = (now % m + m - prev % m) % m;

	return (d > m / 2U) ? (int32_t)d - (int32_t)m : (int32_t)d;
}

void mc_enc_update(struct mc_enc *e, uint32_t raw)
{
	if (!e->primed) {
		e->last_raw = raw;
		e->primed = true;
		e->hist[0] = e->pos;
		e->idx = 1U % e->cfg.window;
		e->filled = 1U;
		return;
	}

	/* Unsigned add keeps wrap-around of the unwrapped position defined. */
	e->pos = (int32_t)((uint32_t)e->pos + (uint32_t)mc_enc_delta(&e->cfg, e->last_raw, raw));
	e->last_raw = raw;

	/* hist[idx] holds the oldest sample once the buffer is full. */
	const uint8_t n = e->filled;
	const int32_t oldest = (n < e->cfg.window) ? e->hist[0] : e->hist[e->idx];
	const int32_t dcount = (int32_t)((uint32_t)e->pos - (uint32_t)oldest);
	const float span = (float)n * e->cfg.ts;

	e->omega_motor = ((float)dcount / (float)e->cfg.cpr) * TWO_PI_F / span;

	e->hist[e->idx] = e->pos;
	e->idx = (uint8_t)((e->idx + 1U) % e->cfg.window);
	if (e->filled < e->cfg.window) {
		e->filled++;
	}
}

float mc_enc_output_rpm(const struct mc_enc *e)
{
	return mc_rad_s_motor_to_rpm_out(e->omega_motor, e->cfg.gear_ratio);
}

float mc_enc_output_rev(const struct mc_enc *e)
{
	return (float)e->pos / ((float)e->cfg.cpr * e->cfg.gear_ratio);
}

float mc_rpm_out_to_rad_s_motor(float rpm, float gear_ratio)
{
	return rpm * gear_ratio * TWO_PI_F / 60.0f;
}

float mc_rad_s_motor_to_rpm_out(float w, float gear_ratio)
{
	return w * 60.0f / (TWO_PI_F * gear_ratio);
}
