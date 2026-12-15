/*
 * NUCLEO-G474RE FOC backend (devicetree: app/boards/nucleo_g474re_foc.overlay).
 *
 *   UH/VH/WH : TIM1 CH1/CH2/CH3 (PA8/PA9/PA10), 20 kHz centre-aligned
 *   UL/VL/WL : TIM1 CH1N/CH2N/CH3N (PA7/PB0/PB1), dead time from st,deadtime
 *   IA / IB  : ADC1_IN1 (PA0) / ADC1_IN2 (PA1), phase-current amplifiers
 *   VDC      : ADC1_IN6 (PC0) through a divider
 *   encoder  : TIM3 encoder mode, CH1 (PB4) / CH2 (PB5)
 *   tick     : TIM6 update interrupt via the counter API
 *
 * BUILD ONLY. This backend compiles in CI; it has never run on an STM32,
 * and no inverter or motor has been connected to it. The Zephyr PWM
 * driver drives the CHx outputs; the CHxN outputs are switched on here
 * with the STM32 LL API, and the outputs are gated with MOE (main output
 * enable). The ADC is read by the control thread with the blocking
 * driver API, not triggered by TIM1 in the PWM centre as a tuned
 * implementation would do (same compromise as the brushed-DC backend).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/device.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <stm32_ll_tim.h>

#include "foc_hal.h"

LOG_MODULE_REGISTER(foc_hal_stm32, LOG_LEVEL_INF);

#define USER_NODE DT_PATH(zephyr_user)

static const struct pwm_dt_spec pwm_u = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, u);
static const struct pwm_dt_spec pwm_v = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, v);
static const struct pwm_dt_spec pwm_w = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, w);
static const struct adc_dt_spec adc_ia = ADC_DT_SPEC_GET_BY_NAME(USER_NODE, ia);
static const struct adc_dt_spec adc_ib = ADC_DT_SPEC_GET_BY_NAME(USER_NODE, ib);
static const struct adc_dt_spec adc_vdc = ADC_DT_SPEC_GET_BY_NAME(USER_NODE, vdc);
static const struct device *const qdec = DEVICE_DT_GET(DT_ALIAS(qdec0));
static const struct device *const tick_counter = DEVICE_DT_GET(DT_ALIAS(ctrl_timer));
static TIM_TypeDef *const tim1 = (TIM_TypeDef *)DT_REG_ADDR(DT_NODELABEL(timers1));

static foc_hal_tick_cb_t tick_cb;

static int read_channel(const struct adc_dt_spec *spec, uint16_t *out)
{
	uint16_t buf;
	struct adc_sequence seq = {
		.buffer = &buf,
		.buffer_size = sizeof(buf),
	};
	int ret = adc_sequence_init_dt(spec, &seq);

	if (ret == 0) {
		ret = adc_read_dt(spec, &seq);
	}
	if (ret == 0) {
		*out = buf;
	}
	return ret;
}

static uint32_t pulse_ns(const struct pwm_dt_spec *spec, float duty)
{
	if (duty <= 0.0f) {
		return 0U;
	}
	if (duty >= 1.0f) {
		return spec->period;
	}
	return (uint32_t)((float)spec->period * duty + 0.5f);
}

int foc_hal_init(void)
{
	int ret;

	if (!pwm_is_ready_dt(&pwm_u) || !pwm_is_ready_dt(&pwm_v) || !pwm_is_ready_dt(&pwm_w)) {
		LOG_ERR("PWM not ready");
		return -ENODEV;
	}
	if (!adc_is_ready_dt(&adc_ia) || !adc_is_ready_dt(&adc_ib) || !adc_is_ready_dt(&adc_vdc)) {
		LOG_ERR("ADC not ready");
		return -ENODEV;
	}
	if (!device_is_ready(qdec) || !device_is_ready(tick_counter)) {
		LOG_ERR("QDEC or tick counter not ready");
		return -ENODEV;
	}
	ret = adc_channel_setup_dt(&adc_ia);
	if (ret == 0) {
		ret = adc_channel_setup_dt(&adc_ib);
	}
	if (ret == 0) {
		ret = adc_channel_setup_dt(&adc_vdc);
	}
	if (ret != 0) {
		LOG_ERR("ADC channel setup: %d", ret);
		return ret;
	}

	/* gates off first, then 50 % on all legs and the low-side outputs */
	LL_TIM_DisableAllOutputs(tim1);
	(void)pwm_set_pulse_dt(&pwm_u, pulse_ns(&pwm_u, 0.5f));
	(void)pwm_set_pulse_dt(&pwm_v, pulse_ns(&pwm_v, 0.5f));
	(void)pwm_set_pulse_dt(&pwm_w, pulse_ns(&pwm_w, 0.5f));
	LL_TIM_CC_EnableChannel(tim1, LL_TIM_CHANNEL_CH1N | LL_TIM_CHANNEL_CH2N |
				      LL_TIM_CHANNEL_CH3N);
	return 0;
}

int foc_hal_read(struct foc_in *in)
{
	static uint32_t last_enc;
	struct sensor_value v;
	int ret = read_channel(&adc_ia, &in->ia_raw);

	if (ret == 0) {
		ret = read_channel(&adc_ib, &in->ib_raw);
	}
	if (ret == 0) {
		ret = read_channel(&adc_vdc, &in->vdc_raw);
	}
	if (sensor_sample_fetch_chan(qdec, SENSOR_CHAN_ENCODER_COUNT) == 0 &&
	    sensor_channel_get(qdec, SENSOR_CHAN_ENCODER_COUNT, &v) == 0) {
		last_enc = (uint32_t)v.val1;
	}
	in->enc_raw = last_enc;
	return ret;
}

void foc_hal_set_pwm(const struct foc_out *out)
{
	if (!out->enable) {
		LL_TIM_DisableAllOutputs(tim1);
		return;
	}
	(void)pwm_set_pulse_dt(&pwm_u, pulse_ns(&pwm_u, out->da));
	(void)pwm_set_pulse_dt(&pwm_v, pulse_ns(&pwm_v, out->db));
	(void)pwm_set_pulse_dt(&pwm_w, pulse_ns(&pwm_w, out->dc));
	LL_TIM_EnableAllOutputs(tim1);
}

static void top_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	if (tick_cb != NULL) {
		tick_cb();
	}
}

int foc_hal_tick_start(uint32_t period_us, foc_hal_tick_cb_t cb)
{
	const struct counter_top_cfg top = {
		.ticks = counter_us_to_ticks(tick_counter, period_us),
		.callback = top_cb,
		.user_data = NULL,
		.flags = 0U,
	};
	int ret;

	tick_cb = cb;
	ret = counter_set_top_value(tick_counter, &top);
	if (ret != 0) {
		LOG_ERR("counter_set_top_value: %d", ret);
		return ret;
	}
	return counter_start(tick_counter);
}

const char *foc_hal_name(void)
{
	return "STM32G474 TIM1 3-phase PWM/ADC/QDEC";
}
