/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#ifdef CONFIG_MOTOR_LOOP_STATS
#include <zephyr/timing/timing.h>
#endif

#include "hal.h"
#include "motor.h"

LOG_MODULE_REGISTER(motor, LOG_LEVEL_INF);

#define CTRL_STACK 2048
#define SPEED_STACK 2048

static struct mc_ctrl ctrl;
static struct k_spinlock ctrl_lock;
static motor_probe_t probe;

static K_SEM_DEFINE(tick_sem, 0, 1000);
static K_SEM_DEFINE(speed_sem, 0, 100);
static K_SEM_DEFINE(ready_sem, 0, 1);

static struct motor_loop_stats stats;

K_THREAD_STACK_DEFINE(ctrl_stack, CTRL_STACK);
K_THREAD_STACK_DEFINE(speed_stack, SPEED_STACK);
static struct k_thread ctrl_thread;
static struct k_thread speed_thread;

static void tick_isr(void)
{
	k_sem_give(&tick_sem);
}

#ifdef CONFIG_MOTOR_LOOP_STATS
static timing_t last_start;
static bool have_last;

static void stats_begin(timing_t *start)
{
	*start = timing_counter_get();
	if (have_last) {
		const uint32_t p = (uint32_t)timing_cycles_to_ns(
			timing_cycles_get(&last_start, start));

		if (!stats.valid || p < stats.period_min_ns) {
			stats.period_min_ns = p;
		}
		if (p > stats.period_max_ns) {
			stats.period_max_ns = p;
		}
		stats.valid = true;
	}
	last_start = *start;
	have_last = true;
}

static void stats_end(timing_t *start)
{
	timing_t end = timing_counter_get();
	const uint32_t e = (uint32_t)timing_cycles_to_ns(timing_cycles_get(start, &end));

	if (e > stats.exec_max_ns) {
		stats.exec_max_ns = e;
	}
}
#endif

static void ctrl_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	const uint32_t period_us = CONFIG_MOTOR_CTRL_PERIOD_US;
	uint32_t tick = 0U;
	bool was_init = true;

	while (true) {
		struct hal_sample s;
		struct mc_bridge_out out;
		struct motor_probe_sample ps;
		bool speed_due;
		motor_probe_t p;

		k_sem_take(&tick_sem, K_FOREVER);
		if (k_sem_count_get(&tick_sem) > 0U) {
			stats.overruns++;
			k_sem_reset(&tick_sem);
		}
#ifdef CONFIG_MOTOR_LOOP_STATS
		timing_t t0;

		stats_begin(&t0);
#endif
		/* Sample first (may block on the ADC), then run the
		 * non-blocking control step under the lock.
		 */
		(void)hal_read_adc(&s);

		const struct mc_ctrl_in in = {
			.now_us = tick * period_us,
			.isense_raw = s.isense_raw,
			.vm_raw = s.vm_raw,
		};

		K_SPINLOCK(&ctrl_lock) {
			mc_ctrl_fast_step(&ctrl, &in, &out);
			speed_due = mc_ctrl_speed_due(&ctrl);
			ps = (struct motor_probe_sample){
				.tick = tick,
				.i_ref = ctrl.i_ref,
				.i_hat = ctrl.i_hat,
				.i_bus = ctrl.i_bus,
				.duty = ctrl.duty,
				.w_ref = ctrl.w_ref,
				.omega = mc_enc_motor_rad_s(&ctrl.enc),
				.vm = ctrl.vm,
				.mode = (uint8_t)ctrl.mode,
				.faults = (uint8_t)mc_fault_active(&ctrl.fm),
			};
			if (was_init && ctrl.state != MC_STATE_INIT) {
				was_init = false;
				k_sem_give(&ready_sem);
			}
		}
		hal_set_bridge(&out);
		if (speed_due) {
			k_sem_give(&speed_sem);
		}
		p = probe;
		if (p != NULL) {
			p(&ps);
		}
		tick++;
		stats.ticks = tick;
#ifdef CONFIG_MOTOR_LOOP_STATS
		stats_end(&t0);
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
		const uint32_t enc = hal_read_encoder();

		K_SPINLOCK(&ctrl_lock) {
			mc_ctrl_speed_step(&ctrl, enc);
		}
	}
}

int motor_init(const struct mc_ctrl_cfg *cfg)
{
	struct mc_ctrl_cfg def;
	int ret;

	if (cfg == NULL) {
		mc_ctrl_default_cfg(&def);
		cfg = &def;
	}
	if ((uint32_t)(cfg->ts * 1e6f + 0.5f) != CONFIG_MOTOR_CTRL_PERIOD_US) {
		LOG_ERR("cfg.ts does not match CONFIG_MOTOR_CTRL_PERIOD_US");
		return -EINVAL;
	}

	ret = hal_init();
	if (ret != 0) {
		LOG_ERR("hal_init failed: %d", ret);
		return ret;
	}
	mc_ctrl_init(&ctrl, cfg);

#ifdef CONFIG_MOTOR_LOOP_STATS
	timing_init();
	timing_start();
#endif

	k_thread_create(&ctrl_thread, ctrl_stack, K_THREAD_STACK_SIZEOF(ctrl_stack),
			ctrl_thread_fn, NULL, NULL, NULL,
			K_PRIO_COOP(CONFIG_MOTOR_CTRL_THREAD_PRIO), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&ctrl_thread, "ctrl");
	k_thread_create(&speed_thread, speed_stack, K_THREAD_STACK_SIZEOF(speed_stack),
			speed_thread_fn, NULL, NULL, NULL,
			K_PRIO_COOP(CONFIG_MOTOR_CTRL_THREAD_PRIO + 1), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&speed_thread, "speed");

	return hal_tick_start(CONFIG_MOTOR_CTRL_PERIOD_US, tick_isr);
}

void motor_reconfigure(const struct mc_ctrl_cfg *cfg)
{
	struct mc_bridge_out out;

	K_SPINLOCK(&ctrl_lock) {
		const uint32_t ticks = ctrl.ticks;
		const uint32_t now = ctrl.now_us;
		const struct mc_isense is = ctrl.isense;
		const float vm = ctrl.vm;

		mc_ctrl_init(&ctrl, cfg);
		/* keep time base and the existing offset calibration */
		ctrl.ticks = ticks;
		ctrl.now_us = now;
		if (is.calibrated) {
			ctrl.isense.offset_v = is.offset_v;
			ctrl.isense.calibrated = true;
			ctrl.state = MC_STATE_READY;
		}
		ctrl.vm = vm;
		ctrl.vm_init = true;
	}
	mc_drv8871_map(MC_BRIDGE_COAST, 0.0f, MC_DECAY_SLOW, &out);
	hal_set_bridge(&out);
}

enum mc_cmd_result motor_command(enum mc_mode mode, float setpoint, bool remote)
{
	enum mc_cmd_result r = MC_CMD_ERR_STATE;

	K_SPINLOCK(&ctrl_lock) {
		r = mc_ctrl_command(&ctrl, mode, setpoint, remote);
	}
	return r;
}

uint32_t motor_clear_faults(void)
{
	uint32_t left = 0U;

	K_SPINLOCK(&ctrl_lock) {
		left = mc_ctrl_clear_faults(&ctrl);
	}
	return left;
}

void motor_get_status(struct mc_ctrl_status *s)
{
	K_SPINLOCK(&ctrl_lock) {
		mc_ctrl_get_status(&ctrl, s);
	}
}

void motor_get_cfg(struct mc_ctrl_cfg *cfg)
{
	K_SPINLOCK(&ctrl_lock) {
		*cfg = ctrl.cfg;
	}
}

void motor_get_loop_stats(struct motor_loop_stats *st)
{
	K_SPINLOCK(&ctrl_lock) {
		*st = stats;
	}
}

void motor_set_probe(motor_probe_t p)
{
	K_SPINLOCK(&ctrl_lock) {
		probe = p;
	}
}

int motor_wait_ready(k_timeout_t timeout)
{
	int ret = k_sem_take(&ready_sem, timeout);

	if (ret == 0) {
		k_sem_give(&ready_sem); /* stay signalled for other waiters */
	}
	return ret;
}
