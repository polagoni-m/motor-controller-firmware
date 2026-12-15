/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#ifdef CONFIG_MOTOR_LOOP_STATS
#include <zephyr/timing/timing.h>
#endif

#include "foc_hal.h"
#include "foc_motor.h"

LOG_MODULE_REGISTER(foc_motor, LOG_LEVEL_INF);

#define CTRL_STACK 2048
#define SPEED_STACK 1024

static struct foc_ctrl ctrl;
static struct k_spinlock ctrl_lock;
static foc_probe_t probe;
static struct foc_loop_stats stats;

static K_SEM_DEFINE(tick_sem, 0, 1000);
static K_SEM_DEFINE(speed_sem, 0, 100);
static K_SEM_DEFINE(ready_sem, 0, 1);

K_THREAD_STACK_DEFINE(foc_ctrl_stack, CTRL_STACK);
K_THREAD_STACK_DEFINE(foc_speed_stack, SPEED_STACK);
static struct k_thread ctrl_thread;
static struct k_thread speed_thread;

static void tick_isr(void)
{
	k_sem_give(&tick_sem);
}

static void ctrl_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	bool was_init = true;

	while (true) {
		struct foc_in in;
		struct foc_out out;
		struct foc_status st;
		bool speed_due;
		foc_probe_t p;

		k_sem_take(&tick_sem, K_FOREVER);
		if (k_sem_count_get(&tick_sem) > 0U) {
			stats.overruns++;
			k_sem_reset(&tick_sem);
		}
#ifdef CONFIG_MOTOR_LOOP_STATS
		timing_t t0 = timing_counter_get();
#endif
		(void)foc_hal_read(&in);

		K_SPINLOCK(&ctrl_lock) {
			foc_ctrl_fast_step(&ctrl, &in, &out);
			speed_due = foc_ctrl_speed_due(&ctrl);
			p = probe;
			if (p != NULL) {
				foc_ctrl_get_status(&ctrl, &st);
			}
			if (was_init && ctrl.state != FOC_ST_INIT) {
				was_init = false;
				k_sem_give(&ready_sem);
			}
		}
		foc_hal_set_pwm(&out);
		if (speed_due) {
			k_sem_give(&speed_sem);
		}
		if (p != NULL) {
			p(&st);
		}
		stats.ticks++;
#ifdef CONFIG_MOTOR_LOOP_STATS
		timing_t t1 = timing_counter_get();
		const uint32_t e = (uint32_t)timing_cycles_to_ns(timing_cycles_get(&t0, &t1));

		if (e > stats.exec_max_ns) {
			stats.exec_max_ns = e;
		}
		stats.valid = true;
#endif
	}
}

static void speed_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	while (true) {
		k_sem_take(&speed_sem, K_FOREVER);
		K_SPINLOCK(&ctrl_lock) {
			foc_ctrl_speed_step(&ctrl);
		}
	}
}

int foc_motor_init(const struct foc_cfg *cfg)
{
	struct foc_cfg def;
	int ret;

	if (cfg == NULL) {
		foc_default_cfg(&def);
		cfg = &def;
	}
	if ((uint32_t)(cfg->ts * 1e6f + 0.5f) != CONFIG_MOTOR_FOC_PERIOD_US) {
		LOG_ERR("cfg.ts does not match CONFIG_MOTOR_FOC_PERIOD_US");
		return -EINVAL;
	}
	ret = foc_hal_init();
	if (ret != 0) {
		LOG_ERR("foc_hal_init failed: %d", ret);
		return ret;
	}
	foc_ctrl_init(&ctrl, cfg);

#ifdef CONFIG_MOTOR_LOOP_STATS
	timing_init();
	timing_start();
#endif
	k_thread_create(&ctrl_thread, foc_ctrl_stack, K_THREAD_STACK_SIZEOF(foc_ctrl_stack),
			ctrl_thread_fn, NULL, NULL, NULL,
			K_PRIO_COOP(CONFIG_MOTOR_CTRL_THREAD_PRIO), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&ctrl_thread, "foc_ctrl");
	k_thread_create(&speed_thread, foc_speed_stack, K_THREAD_STACK_SIZEOF(foc_speed_stack),
			speed_thread_fn, NULL, NULL, NULL,
			K_PRIO_COOP(CONFIG_MOTOR_CTRL_THREAD_PRIO + 1), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&speed_thread, "foc_speed");

	return foc_hal_tick_start(CONFIG_MOTOR_FOC_PERIOD_US, tick_isr);
}

void foc_motor_reconfigure(const struct foc_cfg *cfg)
{
	const struct foc_out off = {0.5f, 0.5f, 0.5f, false};

	K_SPINLOCK(&ctrl_lock) {
		const uint32_t ticks = ctrl.ticks;
		const bool calibrated = (ctrl.state != FOC_ST_INIT);
		const float off_a = ctrl.off_a;
		const float off_b = ctrl.off_b;

		foc_ctrl_init(&ctrl, cfg);
		ctrl.ticks = ticks;
		if (calibrated) {
			/* keep the current-sense offsets; the encoder offset is
			 * calibrated again at the next start
			 */
			ctrl.off_a = off_a;
			ctrl.off_b = off_b;
			ctrl.cal_n = cfg->calib_samples;
			ctrl.state = FOC_ST_READY;
		}
	}
	foc_hal_set_pwm(&off);
}

enum foc_cmd_result foc_motor_command(enum foc_mode mode, float a, float b)
{
	enum foc_cmd_result r = FOC_CMD_ERR_STATE;

	K_SPINLOCK(&ctrl_lock) {
		r = foc_ctrl_command(&ctrl, mode, a, b);
	}
	return r;
}

uint8_t foc_motor_clear_faults(void)
{
	uint8_t left = 0U;

	K_SPINLOCK(&ctrl_lock) {
		left = foc_ctrl_clear_faults(&ctrl);
	}
	return left;
}

int foc_motor_set_source(enum foc_angle_src src)
{
	int r = -1;

	K_SPINLOCK(&ctrl_lock) {
		r = foc_ctrl_set_source(&ctrl, src);
	}
	return r;
}

void foc_motor_get_status(struct foc_status *s)
{
	K_SPINLOCK(&ctrl_lock) {
		foc_ctrl_get_status(&ctrl, s);
	}
}

void foc_motor_get_cfg(struct foc_cfg *cfg)
{
	K_SPINLOCK(&ctrl_lock) {
		*cfg = ctrl.cfg;
	}
}

void foc_motor_get_gains(struct foc_gains *g)
{
	K_SPINLOCK(&ctrl_lock) {
		*g = ctrl.g;
	}
}

void foc_motor_get_loop_stats(struct foc_loop_stats *st)
{
	K_SPINLOCK(&ctrl_lock) {
		*st = stats;
	}
}

void foc_motor_set_probe(foc_probe_t p)
{
	K_SPINLOCK(&ctrl_lock) {
		probe = p;
	}
}

int foc_motor_wait_ready(k_timeout_t timeout)
{
	int ret = k_sem_take(&ready_sem, timeout);

	if (ret == 0) {
		k_sem_give(&ready_sem);
	}
	return ret;
}
