/*
 * Board backend interface. One implementation per target:
 *   hal_sim.c   - native_sim, drives the plant model
 *   hal_stm32.c - NUCLEO-G474RE peripherals from devicetree
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_HAL_H_
#define APP_HAL_H_

#include <stdint.h>

#include "motorctl/drv8871.h"

struct hal_sample {
	uint16_t isense_raw;
	uint16_t vm_raw;
};

typedef void (*hal_tick_cb_t)(void);

/** Configure peripherals; bridge left in coast. */
int hal_init(void);

/** Read current-sense and supply ADC channels (thread context). */
int hal_read_adc(struct hal_sample *s);

/** Raw encoder counter value. */
uint32_t hal_read_encoder(void);

/** Apply IN1/IN2 duties. */
void hal_set_bridge(const struct mc_bridge_out *out);

/** Start the periodic control tick; cb runs in ISR context. */
int hal_tick_start(uint32_t period_us, hal_tick_cb_t cb);

/** Human-readable backend name for the banner. */
const char *hal_name(void);

#endif /* APP_HAL_H_ */
