/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <zephyr/ztest.h>

#include "motorctl/pi.h"

static struct mc_pi_cfg base_cfg(enum mc_aw_mode aw)
{
	return (struct mc_pi_cfg){
		.kp = 2.0f, .ki = 10.0f, .ts = 0.01f,
		.out_min = -1.0f, .out_max = 1.0f, .k_aw = 0.0f, .aw = aw,
	};
}

ZTEST(pi, test_proportional_step)
{
	struct mc_pi pi;
	struct mc_pi_cfg cfg = base_cfg(MC_AW_BACKCALC);

	cfg.ki = 0.0f;
	cfg.out_max = 10.0f;
	cfg.out_min = -10.0f;
	mc_pi_init(&pi, &cfg);
	float u = mc_pi_step(&pi, 1.0f, 0.0f, 0.0f);

	zassert_within(u, 2.0f, 1e-6f);
	u = mc_pi_step(&pi, 1.0f, 0.5f, 0.0f);
	zassert_within(u, 1.0f, 1e-6f);
	u = mc_pi_step(&pi, 1.0f, 0.5f, 0.25f);
	zassert_within(u, 1.25f, 1e-6f, "feed-forward");
	zassert_false(pi.saturated);
}

ZTEST(pi, test_integral_accumulates)
{
	struct mc_pi pi;
	struct mc_pi_cfg cfg = base_cfg(MC_AW_BACKCALC);

	cfg.kp = 0.0f;
	cfg.out_max = 100.0f;
	cfg.out_min = -100.0f;
	mc_pi_init(&pi, &cfg);
	/* Integrator updates after the output: u[n] = ki*ts*n*e. */
	for (int n = 0; n < 10; n++) {
		const float u = mc_pi_step(&pi, 1.0f, 0.0f, 0.0f);

		zassert_within(u, 0.1f * (float)n, 1e-5f, "n=%d u=%f", n, (double)u);
	}
}

ZTEST(pi, test_output_saturation)
{
	struct mc_pi pi;
	struct mc_pi_cfg cfg = base_cfg(MC_AW_BACKCALC);

	mc_pi_init(&pi, &cfg);
	float u = mc_pi_step(&pi, 5.0f, 0.0f, 0.0f);

	zassert_within(u, 1.0f, 1e-6f);
	zassert_true(pi.saturated);
	u = mc_pi_step(&pi, -5.0f, 0.0f, 0.0f);
	zassert_within(u, -1.0f, 1e-6f);
	zassert_true(pi.saturated);
	mc_pi_set_limits(&pi, -0.5f, 0.5f);
	u = mc_pi_step(&pi, 5.0f, 0.0f, 0.0f);
	zassert_within(u, 0.5f, 1e-6f);
}

/* Saturate for 200 steps, then reverse the error; count steps until the
 * output leaves the upper limit.
 */
static int windup_recovery_steps(enum mc_aw_mode aw)
{
	struct mc_pi pi;
	struct mc_pi_cfg cfg = base_cfg(aw);

	mc_pi_init(&pi, &cfg);
	for (int i = 0; i < 200; i++) {
		(void)mc_pi_step(&pi, 2.0f, 0.0f, 0.0f);
	}
	for (int i = 0; i < 1000; i++) {
		if (mc_pi_step(&pi, -0.1f, 0.0f, 0.0f) < cfg.out_max) {
			return i;
		}
	}
	return 1000;
}

ZTEST(pi, test_antiwindup_recovery)
{
	const int none = windup_recovery_steps(MC_AW_NONE);
	const int clamp = windup_recovery_steps(MC_AW_CLAMP);
	const int back = windup_recovery_steps(MC_AW_BACKCALC);

	/* Without anti-windup the integrator holds ~ki*ts*2*200 = 40 units
	 * and needs hundreds of steps to unwind; with it, a few steps.
	 */
	zassert_true(none > 100, "no-AW recovery %d", none);
	zassert_true(clamp <= 2, "clamp recovery %d", clamp);
	zassert_true(back <= 2, "back-calculation recovery %d", back);
}

ZTEST(pi, test_backcalc_integrator_bounded)
{
	struct mc_pi pi;
	struct mc_pi_cfg cfg = base_cfg(MC_AW_BACKCALC);

	mc_pi_init(&pi, &cfg);
	zassert_within(pi.cfg.k_aw, cfg.ki / cfg.kp, 1e-6f, "default Tt = Ti");
	for (int i = 0; i < 10000; i++) {
		(void)mc_pi_step(&pi, 10.0f, 0.0f, 0.0f);
	}
	zassert_true(pi.integ <= cfg.out_max + 1e-6f);
}

ZTEST(pi, test_closed_loop_first_order_plant)
{
	/* Plant y' = (-y + u)/tau (tau = 50 ms), ZOH at 1 ms. Pole-zero
	 * cancellation (ki/kp = 1/tau) gives zero steady-state error.
	 */
	const float ts = 1e-3f, tau = 0.05f, wc = 100.0f;
	struct mc_pi pi;
	struct mc_pi_cfg cfg = {
		.kp = wc * tau, .ki = wc, .ts = ts,
		.out_min = -10.0f, .out_max = 10.0f, .aw = MC_AW_BACKCALC,
	};
	float y = 0.0f;
	const float a = expf(-ts / tau);

	mc_pi_init(&pi, &cfg);
	for (int k = 0; k < 500; k++) {
		const float u = mc_pi_step(&pi, 1.0f, y, 0.0f);

		y = a * y + (1.0f - a) * u;
		if (k == 9) {
			/* ~1 - exp(-wc t) at t = 10 ms -> ~0.63 */
			zassert_within(y, 0.63f, 0.08f, "y(10ms)=%f", (double)y);
		}
	}
	zassert_within(y, 1.0f, 1e-4f, "steady state %f", (double)y);
}

ZTEST(pi, test_reset)
{
	struct mc_pi pi;
	struct mc_pi_cfg cfg = base_cfg(MC_AW_CLAMP);

	mc_pi_init(&pi, &cfg);
	(void)mc_pi_step(&pi, 1.0f, 0.0f, 0.0f);
	mc_pi_reset(&pi, 0.3f);
	zassert_within(pi.integ, 0.3f, 1e-6f);
	mc_pi_reset(&pi, 5.0f);
	zassert_within(pi.integ, 1.0f, 1e-6f, "reset value clamped");
}

ZTEST(pi, test_setpoint_weighting)
{
	struct mc_pi pi;
	struct mc_pi_cfg cfg = base_cfg(MC_AW_BACKCALC);

	cfg.out_max = 100.0f;
	cfg.out_min = -100.0f;
	cfg.b_sp = 0.5f;
	mc_pi_init(&pi, &cfg);
	/* proportional path sees b*ref - meas, integrator sees ref - meas */
	float u = mc_pi_step(&pi, 1.0f, 0.0f, 0.0f);

	zassert_within(u, 1.0f, 1e-6f);
	zassert_within(pi.integ, 0.1f, 1e-6f);
	/* at ref == meas the P path contributes kp*(b-1)*ref */
	u = mc_pi_step(&pi, 1.0f, 1.0f, 0.0f);
	zassert_within(u, -1.0f + 0.1f, 1e-6f);

	cfg.b_sp = 0.0f; /* unset -> 1 */
	mc_pi_init(&pi, &cfg);
	u = mc_pi_step(&pi, 1.0f, 0.0f, 0.0f);
	zassert_within(u, 2.0f, 1e-6f);
}

ZTEST(pi, test_steady_state_with_weighting_and_saturation_limits)
{
	/* Integrator must be allowed past the output limit when b < 1:
	 * first-order plant, ref = 0.9, output limit 1.0; at steady state
	 * I = u - kp*(b*ref - y) = 0.9 + 4*0.45 = 2.7.
	 */
	struct mc_pi pi;
	struct mc_pi_cfg cfg = base_cfg(MC_AW_BACKCALC);
	float y = 0.0f;

	cfg.kp = 4.0f;
	cfg.b_sp = 0.5f;
	mc_pi_init(&pi, &cfg);
	for (int k = 0; k < 5000; k++) {
		const float u = mc_pi_step(&pi, 0.9f, y, 0.0f);

		y += 0.05f * (u - y);
	}
	zassert_within(y, 0.9f, 1e-3f, "y %f", (double)y);
	zassert_within(pi.integ, 2.7f, 1e-2f);
}

ZTEST_SUITE(pi, NULL, NULL, NULL, NULL, NULL);
