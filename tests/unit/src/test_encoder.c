/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/ztest.h>

#include "motorctl/encoder.h"

#define TWO_PI_F 6.28318530718f

static const struct mc_enc_cfg ecfg = {
	.cpr = 48, .gear_ratio = 47.0f, .counter_modulus = 65520U, .ts = 1e-3f, .window = 10U,
};

ZTEST(encoder, test_delta_wraps)
{
	zassert_equal(mc_enc_delta(&ecfg, 100U, 145U), 45);
	zassert_equal(mc_enc_delta(&ecfg, 145U, 100U), -45);
	zassert_equal(mc_enc_delta(&ecfg, 65510U, 5U), 15, "forward across wrap");
	zassert_equal(mc_enc_delta(&ecfg, 5U, 65510U), -15, "reverse across wrap");

	const struct mc_enc_cfg c32 = {.cpr = 48, .gear_ratio = 1.0f, .counter_modulus = 0U};

	zassert_equal(mc_enc_delta(&c32, 0xFFFFFFF0U, 0x10U), 32);
	zassert_equal(mc_enc_delta(&c32, 0x10U, 0xFFFFFFF0U), -32);
}

ZTEST(encoder, test_constant_speed)
{
	struct mc_enc e;
	uint32_t raw = 65000U; /* start near the wrap point */

	mc_enc_init(&e, &ecfg);
	/* 45 counts/ms = 45000 counts/s = 937.5 motor rev/s */
	for (int k = 0; k < 50; k++) {
		mc_enc_update(&e, raw);
		raw = (raw + 45U) % 65520U;
	}
	const float w_expected = 45.0f / 48.0f * TWO_PI_F / 1e-3f;

	zassert_within(mc_enc_motor_rad_s(&e), w_expected, 1e-2f * w_expected);
	/* 45 counts/ms -> 56250 rpm motor -> 1196.8 rpm output at 47:1 */
	zassert_within(mc_enc_output_rpm(&e), 45.0f / 48.0f * 60000.0f / 47.0f, 0.5f);
}

ZTEST(encoder, test_reverse_and_resolution)
{
	struct mc_enc e;
	uint32_t raw = 20U;

	mc_enc_init(&e, &ecfg);
	mc_enc_update(&e, raw);
	/* 1 count per window of 10 ms in reverse */
	for (int k = 0; k < 30; k++) {
		if (k % 10 == 0) {
			raw = (raw + 65520U - 1U) % 65520U;
		}
		mc_enc_update(&e, raw);
	}
	/* resolution: 1 count / (48 * 10 ms) = 2.083 rev/s motor = 2.66 rpm output */
	zassert_within(mc_enc_output_rpm(&e), -60.0f / (48.0f * 0.01f) / 47.0f, 0.01f);
}

ZTEST(encoder, test_partial_window)
{
	struct mc_enc e;

	mc_enc_init(&e, &ecfg);
	mc_enc_update(&e, 0U);
	mc_enc_update(&e, 10U);
	/* only one interval available: speed uses 1 ms span */
	zassert_within(mc_enc_motor_rad_s(&e), 10.0f / 48.0f * TWO_PI_F / 1e-3f, 0.1f);
	mc_enc_update(&e, 20U);
	zassert_within(mc_enc_motor_rad_s(&e), 10.0f / 48.0f * TWO_PI_F / 1e-3f, 0.1f);
}

ZTEST(encoder, test_position_and_units)
{
	struct mc_enc e;
	uint32_t raw = 0U;

	mc_enc_init(&e, &ecfg);
	mc_enc_update(&e, raw);
	for (int k = 0; k < 47; k++) {
		raw = (raw + 48U) % 65520U;
		mc_enc_update(&e, raw);
	}
	zassert_within(mc_enc_output_rev(&e), 1.0f, 1e-5f, "47 motor revs = 1 output rev");
	zassert_within(mc_rpm_out_to_rad_s_motor(60.0f, 47.0f), 47.0f * TWO_PI_F, 1e-3f);
	zassert_within(mc_rad_s_motor_to_rpm_out(47.0f * TWO_PI_F, 47.0f), 60.0f, 1e-3f);
}

ZTEST_SUITE(encoder, NULL, NULL, NULL, NULL, NULL);
