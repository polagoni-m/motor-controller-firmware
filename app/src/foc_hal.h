/*
 * Board backend for the FOC configuration (CONFIG_MOTOR_FOC). One
 * implementation per target:
 *   foc_hal_sim.c   - native_sim, drives the PMSM plant model
 *   foc_hal_stm32.c - NUCLEO-G474RE, TIM1 3-phase PWM (build only)
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_FOC_HAL_H_
#define APP_FOC_HAL_H_

#include <stdint.h>

#include "foc/foc_ctrl.h"

typedef void (*foc_hal_tick_cb_t)(void);

/** Configure peripherals; all six switches off. */
int foc_hal_init(void);

/** Phase-current, DC-bus and encoder samples of the latest PWM period. */
int foc_hal_read(struct foc_in *in);

/** Write the three leg duties (applied from the next PWM period). */
void foc_hal_set_pwm(const struct foc_out *out);

/** Start the periodic tick; cb runs in ISR context. */
int foc_hal_tick_start(uint32_t period_us, foc_hal_tick_cb_t cb);

const char *foc_hal_name(void);

#endif /* APP_FOC_HAL_H_ */
