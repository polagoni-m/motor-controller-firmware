/*
 * Sanity checks of the simulation plant against closed-form steady states.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <zephyr/ztest.h>

#include "plant/dc_motor.h"

static struct plant pl;
static struct plant_params pp;

static void before(void *f)
{
	ARG_UNUSED(f);
	plant_default_params(&pp);
	pp.adc_noise_lsb = 0.0;
	plant_init(&pl, &pp);
}

ZTEST(plant, test_no_load_speed_matches_closed_form)
{
	plant_set_bridge(&pl, 1.0, 0.0); /* full forward */
	plant_advance(&pl, 1.0);

	const double r = pp.r_motor + pp.r_bridge;
	/* Kt i = b w + tc (tanh ~ 1);  V = R i + Ke w */
	const double w = (pp.vm - r * pp.tc / pp.kt) / (pp.ke + r * pp.b / pp.kt);

	zassert_within(pl.w, w, 1e-3 * w, "w %f expected %f", pl.w, w);
	/* ~200 rpm at the output for this nominal motor */
	zassert_true(plant_output_rpm(&pl) > 190.0 && plant_output_rpm(&pl) < 215.0, "%f",
		     plant_output_rpm(&pl));
}

ZTEST(plant, test_locked_rotor_current_and_sensor)
{
	plant_set_locked(&pl, true);
	plant_set_bridge(&pl, 1.0, 0.7); /* slow decay, d = 0.3 */
	plant_advance(&pl, 0.05);
	plant_sample(&pl);

	const double i = 0.3 * pp.vm / (pp.r_motor + pp.r_bridge);

	zassert_within(pl.i, i, 1e-4);
	zassert_within(pl.i_bus, 0.3 * i, 1e-4, "shunt sees d * i");
	const double code = (0.3 * i + pp.isense_offset_v) / 3.3 * 4095.0;

	zassert_within((double)pl.adc_isense, code, 1.0);
	zassert_within((double)pl.adc_vm, 12.0 * 22.0 / 122.0 / 3.3 * 4095.0, 1.0);
}

ZTEST(plant, test_itrip_limits_current)
{
	plant_set_locked(&pl, true);
	plant_set_bridge(&pl, 1.0, 0.0); /* 12 V into 2.67 Ohm would be 4.5 A */
	plant_advance(&pl, 0.02);
	zassert_true(pl.i < pp.i_trip + 0.05 && pl.i > pp.i_trip - 0.1, "i %f", pl.i);
}

ZTEST(plant, test_regeneration_reads_zero)
{
	plant_set_bridge(&pl, 1.0, 0.0);
	plant_advance(&pl, 0.5);
	plant_set_bridge(&pl, 1.0, 0.8); /* d = 0.2, far below back-EMF */
	plant_advance(&pl, 0.001);
	plant_sample(&pl);
	zassert_true(pl.i < -0.5, "braking current %f", pl.i);
	zassert_true(pl.i_bus < 0.0);
	zassert_within((double)pl.adc_isense, pp.isense_offset_v / 3.3 * 4095.0, 2.0,
		       "unidirectional amplifier clips at the offset");
}

ZTEST(plant, test_coast_current_decays_to_zero)
{
	plant_set_bridge(&pl, 1.0, 0.0);
	plant_advance(&pl, 0.5);
	const double w0 = pl.w;

	plant_set_bridge(&pl, 0.0, 0.0);
	plant_advance(&pl, 0.002);
	zassert_within(pl.i, 0.0, 1e-12);
	plant_advance(&pl, 0.1);
	zassert_true(pl.w < w0 && pl.w > 0.0, "coasting down");
}

ZTEST(plant, test_actuation_delay_and_encoder)
{
	plant_set_bridge(&pl, 1.0, 0.0);
	plant_advance(&pl, 40e-6);
	zassert_within(pl.in1, 0.0, 1e-12, "not applied before act_delay");
	plant_advance(&pl, 20e-6);
	zassert_within(pl.in1, 1.0, 1e-12);

	plant_advance(&pl, 0.3);
	plant_sample(&pl);
	const double counts = floor(pl.theta / (2.0 * 3.14159265358979) * 48.0);

	zassert_equal(pl.enc_raw, (uint32_t)fmod(counts, 65520.0));
}

ZTEST_SUITE(plant, NULL, NULL, before, NULL, NULL);
