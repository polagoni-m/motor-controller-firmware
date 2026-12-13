/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/ztest.h>

#include "motorctl/isense.h"

static const struct mc_isense_cfg icfg = {
	.adc = {.vref = 3.3f, .full_scale = 4095U},
	.volts_per_amp = 1.0f,
	.cal_samples = 256U,
	.max_offset_v = 0.1f,
};

static uint16_t code_for(float volts)
{
	return (uint16_t)(volts / 3.3f * 4095.0f + 0.5f);
}

ZTEST(isense, test_adc_to_volts)
{
	zassert_within(mc_adc_to_volts(&icfg.adc, 0U), 0.0f, 1e-6f);
	zassert_within(mc_adc_to_volts(&icfg.adc, 4095U), 3.3f, 1e-5f);
	zassert_within(mc_adc_to_volts(&icfg.adc, 5000U), 3.3f, 1e-5f, "codes above full scale clamp");
	/* one LSB is ~0.81 mV, i.e. ~0.81 mA at 1 V/A */
	zassert_within(mc_adc_to_volts(&icfg.adc, 1U), 3.3f / 4095.0f, 1e-7f);
}

ZTEST(isense, test_offset_calibration)
{
	struct mc_isense s;

	mc_isense_init(&s, &icfg);
	mc_isense_cal_begin(&s);
	/* 12 mV offset with +-1 LSB dither around code 15 */
	enum mc_cal_status st = MC_CAL_BUSY;

	for (int i = 0; i < 256; i++) {
		st = mc_isense_cal_add(&s, (uint16_t)(15 + (i % 3) - 1));
		if (i < 255) {
			zassert_equal(st, MC_CAL_BUSY);
		}
	}
	zassert_equal(st, MC_CAL_DONE);
	zassert_true(s.calibrated);
	zassert_within(s.offset_v, 15.0f * 3.3f / 4095.0f, 1e-3f);

	/* 1.000 A on top of the offset reads 1.000 A within one LSB */
	const uint16_t raw = code_for(1.0f + s.offset_v);

	zassert_within(mc_isense_amps(&s, raw), 1.0f, 1e-3f);
	zassert_within(mc_isense_amps(&s, 15U), 0.0f, 1e-3f, "offset removed");
	/* the 2.1 A hardware trip point maps to 2.1 V, well inside the range */
	zassert_within(mc_isense_amps(&s, code_for(2.1f + s.offset_v)), 2.1f, 1e-3f);
}

ZTEST(isense, test_calibration_rejects_large_offset)
{
	struct mc_isense s;
	enum mc_cal_status st = MC_CAL_BUSY;

	mc_isense_init(&s, &icfg);
	mc_isense_cal_begin(&s);
	for (int i = 0; i < 256; i++) {
		st = mc_isense_cal_add(&s, code_for(0.25f)); /* e.g. motor not stopped */
	}
	zassert_equal(st, MC_CAL_FAIL);
	zassert_false(s.calibrated);
	zassert_within(s.offset_v, 0.0f, 1e-9f, "previous offset kept");
}

ZTEST(isense, test_vm_divider)
{
	const struct mc_vsense_cfg v = {
		.adc = {.vref = 3.3f, .full_scale = 4095U}, .r_top = 100e3f, .r_bottom = 22e3f,
	};
	const uint16_t raw12 = code_for(12.0f * 22.0f / 122.0f);

	zassert_within(mc_vsense_volts(&v, raw12), 12.0f, 0.01f);
	/* full scale corresponds to 3.3 * 122/22 = 18.3 V */
	zassert_within(mc_vsense_volts(&v, 4095U), 18.3f, 0.01f);
}

ZTEST_SUITE(isense, NULL, NULL, NULL, NULL, NULL);
