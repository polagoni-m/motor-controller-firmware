/*
 * Quadrature encoder count -> position and speed.
 *
 * Speed is estimated with a fixed-time window (M method): the count
 * difference over the last N samples divided by N*Ts. A longer window
 * gives finer speed resolution (1 count per window) at the cost of
 * ~N*Ts/2 of delay, which the speed loop design has to account for.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MOTORCTL_ENCODER_H_
#define MOTORCTL_ENCODER_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MC_ENC_MAX_WINDOW 64

struct mc_enc_cfg {
	int32_t cpr;              /**< quadrature counts per motor revolution (x4) */
	float gear_ratio;         /**< motor revolutions per output revolution */
	uint32_t counter_modulus; /**< hardware counter wraps at this value; 0 = 2^32 */
	float ts;                 /**< update period [s] */
	uint8_t window;           /**< speed window in samples, 1..MC_ENC_MAX_WINDOW */
};

struct mc_enc {
	struct mc_enc_cfg cfg;
	int32_t hist[MC_ENC_MAX_WINDOW]; /**< unwrapped positions */
	uint8_t idx;
	uint8_t filled;
	int32_t pos;          /**< unwrapped position [counts] */
	uint32_t last_raw;
	bool primed;
	float omega_motor;    /**< estimated motor speed [rad/s] */
};

void mc_enc_init(struct mc_enc *e, const struct mc_enc_cfg *cfg);
void mc_enc_reset(struct mc_enc *e);

/** Feed one raw hardware counter value (called every ts). */
void mc_enc_update(struct mc_enc *e, uint32_t raw);

/** Signed count difference between two raw readings, handling wrap. */
int32_t mc_enc_delta(const struct mc_enc_cfg *cfg, uint32_t prev, uint32_t now);

static inline float mc_enc_motor_rad_s(const struct mc_enc *e)
{
	return e->omega_motor;
}

/** Output-shaft speed [rpm]. */
float mc_enc_output_rpm(const struct mc_enc *e);

/** Output-shaft position [revolutions]. */
float mc_enc_output_rev(const struct mc_enc *e);

/** Unit conversions between output rpm and motor rad/s. */
float mc_rpm_out_to_rad_s_motor(float rpm, float gear_ratio);
float mc_rad_s_motor_to_rpm_out(float w, float gear_ratio);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTL_ENCODER_H_ */
