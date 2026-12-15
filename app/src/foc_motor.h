/*
 * RTOS wrapper around the portable FOC controller (lib/foc): current-loop
 * and speed-loop threads, locking, thread-safe command/status API.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_FOC_MOTOR_H_
#define APP_FOC_MOTOR_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>

#include "foc/foc_ctrl.h"

/** Called from the current-loop thread after every fast step. */
typedef void (*foc_probe_t)(const struct foc_status *s);

struct foc_loop_stats {
	uint32_t ticks;
	uint32_t overruns;
	uint32_t exec_max_ns;
	bool valid;
};

/** Start the backend, controller (cfg NULL = defaults), threads and tick. */
int foc_motor_init(const struct foc_cfg *cfg);

/** Re-initialise the controller; keeps the current-sense offsets. */
void foc_motor_reconfigure(const struct foc_cfg *cfg);

enum foc_cmd_result foc_motor_command(enum foc_mode mode, float a, float b);
uint8_t foc_motor_clear_faults(void);
int foc_motor_set_source(enum foc_angle_src src);
void foc_motor_get_status(struct foc_status *s);
void foc_motor_get_cfg(struct foc_cfg *cfg);
void foc_motor_get_gains(struct foc_gains *g);
void foc_motor_get_loop_stats(struct foc_loop_stats *st);
void foc_motor_set_probe(foc_probe_t probe);

/** Block until the current-sense offset calibration finished. */
int foc_motor_wait_ready(k_timeout_t timeout);

#endif /* APP_FOC_MOTOR_H_ */
