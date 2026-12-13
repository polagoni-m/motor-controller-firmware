/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include "motorctl/isense.h"

float mc_adc_to_volts(const struct mc_adc_cfg *adc, uint16_t raw)
{
	if (raw > adc->full_scale) {
		raw = adc->full_scale;
	}
	return (float)raw * adc->vref / (float)adc->full_scale;
}

void mc_isense_init(struct mc_isense *s, const struct mc_isense_cfg *cfg)
{
	s->cfg = *cfg;
	s->offset_v = 0.0f;
	s->acc = 0U;
	s->n = 0U;
	s->calibrated = false;
}

void mc_isense_cal_begin(struct mc_isense *s)
{
	s->acc = 0U;
	s->n = 0U;
}

enum mc_cal_status mc_isense_cal_add(struct mc_isense *s, uint16_t raw)
{
	s->acc += raw;
	s->n++;
	if (s->n < s->cfg.cal_samples) {
		return MC_CAL_BUSY;
	}

	const float mean_raw = (float)s->acc / (float)s->n;
	const float off = mean_raw * s->cfg.adc.vref / (float)s->cfg.adc.full_scale;

	s->acc = 0U;
	s->n = 0U;
	if (off > s->cfg.max_offset_v || off < -s->cfg.max_offset_v) {
		return MC_CAL_FAIL;
	}
	s->offset_v = off;
	s->calibrated = true;
	return MC_CAL_DONE;
}

float mc_isense_amps(const struct mc_isense *s, uint16_t raw)
{
	return (mc_adc_to_volts(&s->cfg.adc, raw) - s->offset_v) / s->cfg.volts_per_amp;
}

float mc_vsense_volts(const struct mc_vsense_cfg *cfg, uint16_t raw)
{
	const float v_pin = mc_adc_to_volts(&cfg->adc, raw);

	return v_pin * (cfg->r_top + cfg->r_bottom) / cfg->r_bottom;
}
