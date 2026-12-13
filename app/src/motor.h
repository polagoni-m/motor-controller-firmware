/*
 * RTOS wrapper around the portable controller: control/speed threads,
 * locking, and a thread-safe command/status API.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_MOTOR_H_
#define APP_MOTOR_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>

#include "motorctl/ctrl.h"

/** One sample handed to the optional probe from the current-loop thread. */
struct motor_probe_sample {
	uint32_t tick;
	float i_ref;
	float i_hat;
	float i_bus;
	float duty;
	float w_ref;
	float omega;
	float vm;
	uint8_t mode;
	uint8_t faults;
};

typedef void (*motor_probe_t)(const struct motor_probe_sample *s);

struct motor_loop_stats {
	uint32_t ticks;
	uint32_t overruns;   /**< tick arrived while the previous one was pending */
	uint32_t period_min_ns;
	uint32_t period_max_ns;
	uint32_t exec_max_ns;
	bool valid;          /**< timing measured (CONFIG_MOTOR_LOOP_STATS) */
};

/** Initialise backend + controller with @p cfg (NULL = defaults) and start
 *  the control threads and tick.
 */
int motor_init(const struct mc_ctrl_cfg *cfg);

/** Re-initialise the controller (e.g. different gains); bridge -> coast. */
void motor_reconfigure(const struct mc_ctrl_cfg *cfg);

enum mc_cmd_result motor_command(enum mc_mode mode, float setpoint, bool remote);
uint32_t motor_clear_faults(void);
void motor_get_status(struct mc_ctrl_status *s);
void motor_get_cfg(struct mc_ctrl_cfg *cfg);
void motor_get_loop_stats(struct motor_loop_stats *st);

/** Install a probe called every current-loop tick (NULL to remove). */
void motor_set_probe(motor_probe_t probe);

/** Block until the current-sense calibration finished (or timeout). */
int motor_wait_ready(k_timeout_t timeout);

#endif /* APP_MOTOR_H_ */
