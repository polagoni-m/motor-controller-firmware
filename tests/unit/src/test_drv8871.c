/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <zephyr/ztest.h>

#include "motorctl/drv8871.h"

static void expect(enum mc_bridge_mode m, float duty, enum mc_decay dec, float in1, float in2)
{
	struct mc_bridge_out o;

	mc_drv8871_map(m, duty, dec, &o);
	zassert_within(o.in1, in1, 1e-6f, "mode %d duty %f: in1 %f != %f", m, (double)duty,
		       (double)o.in1, (double)in1);
	zassert_within(o.in2, in2, 1e-6f, "mode %d duty %f: in2 %f != %f", m, (double)duty,
		       (double)o.in2, (double)in2);
}

ZTEST(drv8871, test_static_truth_table)
{
	/* coast: IN1=0 IN2=0; brake: IN1=1 IN2=1 (duty ignored) */
	expect(MC_BRIDGE_COAST, 0.7f, MC_DECAY_SLOW, 0.0f, 0.0f);
	expect(MC_BRIDGE_BRAKE, -0.7f, MC_DECAY_FAST, 1.0f, 1.0f);
	/* full forward: IN1=1 IN2=0; full reverse: IN1=0 IN2=1 */
	expect(MC_BRIDGE_DRIVE, 1.0f, MC_DECAY_SLOW, 1.0f, 0.0f);
	expect(MC_BRIDGE_DRIVE, -1.0f, MC_DECAY_SLOW, 0.0f, 1.0f);
	expect(MC_BRIDGE_DRIVE, 1.0f, MC_DECAY_FAST, 1.0f, 0.0f);
	expect(MC_BRIDGE_DRIVE, -1.0f, MC_DECAY_FAST, 0.0f, 1.0f);
}

ZTEST(drv8871, test_slow_decay_pwm)
{
	/* forward slow decay: IN1 = 1, IN2 = PWM(1-d); reverse: IN1 = PWM(1-|d|), IN2 = 1 */
	expect(MC_BRIDGE_DRIVE, 0.3f, MC_DECAY_SLOW, 1.0f, 0.7f);
	expect(MC_BRIDGE_DRIVE, -0.3f, MC_DECAY_SLOW, 0.7f, 1.0f);
	/* zero duty in slow decay = brake */
	expect(MC_BRIDGE_DRIVE, 0.0f, MC_DECAY_SLOW, 1.0f, 1.0f);
}

ZTEST(drv8871, test_fast_decay_pwm)
{
	/* forward fast decay: IN1 = PWM(d), IN2 = 0; reverse: IN1 = 0, IN2 = PWM(|d|) */
	expect(MC_BRIDGE_DRIVE, 0.3f, MC_DECAY_FAST, 0.3f, 0.0f);
	expect(MC_BRIDGE_DRIVE, -0.3f, MC_DECAY_FAST, 0.0f, 0.3f);
	/* zero duty in fast decay = coast */
	expect(MC_BRIDGE_DRIVE, 0.0f, MC_DECAY_FAST, 0.0f, 0.0f);
}

ZTEST(drv8871, test_clamp_and_nan)
{
	expect(MC_BRIDGE_DRIVE, 1.7f, MC_DECAY_SLOW, 1.0f, 0.0f);
	expect(MC_BRIDGE_DRIVE, -3.0f, MC_DECAY_FAST, 0.0f, 1.0f);
	expect(MC_BRIDGE_DRIVE, NAN, MC_DECAY_SLOW, 0.0f, 0.0f);
}

ZTEST(drv8871, test_average_voltage_linear_in_slow_decay)
{
	for (int k = -20; k <= 20; k++) {
		const float d = (float)k / 20.0f;
		struct mc_bridge_out o;

		mc_drv8871_map(MC_BRIDGE_DRIVE, d, MC_DECAY_SLOW, &o);
		zassert_within(mc_drv8871_avg_voltage_frac(&o), d, 1e-6f);
		zassert_true(o.in1 >= 0.0f && o.in1 <= 1.0f && o.in2 >= 0.0f && o.in2 <= 1.0f);
		/* slow decay never coasts: one input is always fully on */
		zassert_true(o.in1 == 1.0f || o.in2 == 1.0f);
	}
}

ZTEST_SUITE(drv8871, NULL, NULL, NULL, NULL, NULL);
