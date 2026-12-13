/*
 * NUCLEO-G474RE backend (devicetree: app/boards/nucleo_g474re.overlay).
 *
 *   IN1/IN2 : TIM1 CH1 (PA8, D7) / CH2 (PA9, D8), 20 kHz edge-aligned PWM
 *   ISENSE  : ADC1_IN1 (PA0, A0)
 *   VM sense: ADC1_IN2 (PA1, A1) through a 100k/22k divider
 *   encoder : TIM3 encoder mode, CH1 (PB4, D5) / CH2 (PB5, D4)
 *   tick    : TIM6 update interrupt via the counter API
 *
 * This backend builds in CI but has not been run on hardware yet.
 * Production firmware would trigger the ADC from TIM1 and run the current
 * loop in the ADC interrupt; here the tick ISR wakes a cooperative thread
 * so that only portable Zephyr driver APIs are used.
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

#include "hal.h"

LOG_MODULE_REGISTER(hal_stm32, LOG_LEVEL_INF);

#define USER_NODE DT_PATH(zephyr_user)

static const struct pwm_dt_spec pwm_in1 = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, in1);
static const struct pwm_dt_spec pwm_in2 = PWM_DT_SPEC_GET_BY_NAME(USER_NODE, in2);
static const struct adc_dt_spec adc_isense = ADC_DT_SPEC_GET_BY_NAME(USER_NODE, isense);
static const struct adc_dt_spec adc_vm = ADC_DT_SPEC_GET_BY_NAME(USER_NODE, vm);
static const struct device *const qdec = DEVICE_DT_GET(DT_ALIAS(qdec0));
static const struct device *const tick_counter = DEVICE_DT_GET(DT_ALIAS(ctrl_timer));

static hal_tick_cb_t tick_cb;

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

int hal_init(void)
{
	int ret;

	if (!pwm_is_ready_dt(&pwm_in1) || !pwm_is_ready_dt(&pwm_in2)) {
		LOG_ERR("PWM not ready");
		return -ENODEV;
	}
	if (!adc_is_ready_dt(&adc_isense) || !adc_is_ready_dt(&adc_vm)) {
		LOG_ERR("ADC not ready");
		return -ENODEV;
	}
	if (!device_is_ready(qdec) || !device_is_ready(tick_counter)) {
		LOG_ERR("QDEC or tick counter not ready");
		return -ENODEV;
	}

	ret = adc_channel_setup_dt(&adc_isense);
	if (ret == 0) {
		ret = adc_channel_setup_dt(&adc_vm);
	}
	if (ret != 0) {
		LOG_ERR("ADC channel setup: %d", ret);
		return ret;
	}

	/* coast until the controller decides otherwise */
	const struct mc_bridge_out coast = {0.0f, 0.0f};

	hal_set_bridge(&coast);
	return 0;
}

int hal_read_adc(struct hal_sample *s)
{
	int ret = read_channel(&adc_isense, &s->isense_raw);

	if (ret == 0) {
		ret = read_channel(&adc_vm, &s->vm_raw);
	}
	return ret;
}

uint32_t hal_read_encoder(void)
{
	/* On a read error repeat the last count (zero speed for one sample)
	 * instead of returning 0, which the wrap logic would turn into a
	 * jump of up to half the counter range.
	 */
	static uint32_t last;
	struct sensor_value v;

	if (sensor_sample_fetch_chan(qdec, SENSOR_CHAN_ENCODER_COUNT) == 0 &&
	    sensor_channel_get(qdec, SENSOR_CHAN_ENCODER_COUNT, &v) == 0) {
		last = (uint32_t)v.val1;
	}
	return last;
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

void hal_set_bridge(const struct mc_bridge_out *out)
{
	(void)pwm_set_pulse_dt(&pwm_in1, pulse_ns(&pwm_in1, out->in1));
	(void)pwm_set_pulse_dt(&pwm_in2, pulse_ns(&pwm_in2, out->in2));
}

static void top_cb(const struct device *dev, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	if (tick_cb != NULL) {
		tick_cb();
	}
}

int hal_tick_start(uint32_t period_us, hal_tick_cb_t cb)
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

const char *hal_name(void)
{
	return "STM32G474 PWM/ADC/QDEC";
}
