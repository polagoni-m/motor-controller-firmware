/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "can_if.h"
#include "motor.h"
#include "motorctl/canproto.h"
#ifdef CONFIG_MOTOR_UDS
#include "uds_app.h"
#endif

LOG_MODULE_REGISTER(can_if, LOG_LEVEL_INF);

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

CAN_MSGQ_DEFINE(cmd_msgq, 8);

#define RX_STACK 1536
#define TX_STACK 1536
K_THREAD_STACK_DEFINE(rx_stack, RX_STACK);
K_THREAD_STACK_DEFINE(tx_stack, TX_STACK);
static struct k_thread rx_thread;
static struct k_thread tx_thread;

static uint8_t node;
static struct can_if_stats stats;
static struct k_spinlock stats_lock;

static void to_mc(const struct can_frame *in, struct mc_can_frame *out)
{
	out->id = in->id;
	out->dlc = in->dlc;
	memcpy(out->data, in->data, sizeof(out->data));
}

static void from_mc(const struct mc_can_frame *in, struct can_frame *out)
{
	memset(out, 0, sizeof(*out));
	out->id = in->id;
	out->dlc = in->dlc;
	memcpy(out->data, in->data, sizeof(in->data));
}

static void rx_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	struct mc_ctrl_cfg cfg;
	bool have_last = false;
	uint8_t last_counter = 0U;

	motor_get_cfg(&cfg);

	while (true) {
		struct can_frame frame;
		struct mc_can_frame f;
		struct mc_cmd cmd;

		k_msgq_get(&cmd_msgq, &frame, K_FOREVER);
		to_mc(&frame, &f);

		if (mc_can_decode_cmd(node, &f, &cfg.limits, &cmd) != MC_CAN_OK) {
			K_SPINLOCK(&stats_lock) {
				stats.rx_rejected++;
			}
			continue;
		}
		/* A sender that repeats the same frame is treated as stuck:
		 * it must not keep the command watchdog alive.
		 */
		if (have_last && cmd.counter == last_counter) {
			K_SPINLOCK(&stats_lock) {
				stats.rx_stale++;
			}
			continue;
		}
		have_last = true;
		last_counter = cmd.counter;

#ifdef CONFIG_MOTOR_UDS
		/* no motion while a diagnostic programming session is active */
		if (uds_app_motion_inhibited()) {
			K_SPINLOCK(&stats_lock) {
				stats.rx_ok++;
				stats.rx_cmd_refused++;
			}
			continue;
		}
#endif
		if (cmd.flags & MC_CMD_FLAG_CLEAR_FAULTS) {
			(void)motor_clear_faults();
		}
		const enum mc_cmd_result r = motor_command(cmd.mode, cmd.setpoint, true);

		K_SPINLOCK(&stats_lock) {
			stats.rx_ok++;
			if (r != MC_CMD_OK) {
				stats.rx_cmd_refused++;
			}
		}
	}
}

static void send(const struct mc_can_frame *f)
{
	struct can_frame frame;

	from_mc(f, &frame);
	const int ret = can_send(can_dev, &frame, K_MSEC(5), NULL, NULL);

	K_SPINLOCK(&stats_lock) {
		if (ret == 0) {
			stats.tx_ok++;
		} else {
			stats.tx_err++;
		}
	}
}

static void tx_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	const uint32_t hb_div = CONFIG_MOTOR_HEARTBEAT_PERIOD_MS / CONFIG_MOTOR_TELEM_PERIOD_MS;
	uint32_t n = 0U;
	uint8_t hb_counter = 0U;
	int64_t next = k_uptime_get();

	while (true) {
		struct mc_ctrl_status s;
		struct mc_can_frame f;

		next += CONFIG_MOTOR_TELEM_PERIOD_MS;
		k_sleep(K_TIMEOUT_ABS_MS(next));
		motor_get_status(&s);

		const struct mc_telem t = {
			.speed_rpm = s.speed_rpm,
			.current_a = s.i_hat,
			.vm_v = s.vm,
			.mode = (uint8_t)s.mode,
			.faults = (uint8_t)s.faults,
		};

		mc_can_encode_telem(node, &t, &f);
		send(&f);

		if (hb_div == 0U || (n % hb_div) == 0U) {
			struct can_if_stats st;

			can_if_get_stats(&st);
			const struct mc_heartbeat h = {
				.state = (uint8_t)s.state,
				.faults = (uint8_t)s.faults,
				.uptime_ms = k_uptime_get_32(),
				.cmd_count = (uint8_t)st.rx_ok,
				.counter = hb_counter++,
			};

			mc_can_encode_heartbeat(node, &h, &f);
			send(&f);
		}
		n++;
	}
}

int can_if_init(uint8_t node_id)
{
	int ret;

	node = node_id;
	if (!device_is_ready(can_dev)) {
		LOG_ERR("CAN device not ready");
		return -ENODEV;
	}
	ret = can_set_mode(can_dev, IS_ENABLED(CONFIG_MOTOR_CAN_LOOPBACK) ? CAN_MODE_LOOPBACK
									  : CAN_MODE_NORMAL);
	if (ret != 0) {
		LOG_ERR("can_set_mode: %d", ret);
		return ret;
	}
	ret = can_set_bitrate(can_dev, MC_CAN_BITRATE);
	if (ret != 0 && ret != -ENOTSUP) {
		LOG_ERR("can_set_bitrate: %d", ret);
		return ret;
	}
	ret = can_start(can_dev);
	if (ret != 0 && ret != -EALREADY) {
		LOG_ERR("can_start: %d", ret);
		return ret;
	}

	const struct can_filter filter = {
		.id = MC_CAN_ID_CMD_BASE + node,
		.mask = CAN_STD_ID_MASK,
		.flags = 0U,
	};

	ret = can_add_rx_filter_msgq(can_dev, &cmd_msgq, &filter);
	if (ret < 0) {
		LOG_ERR("can_add_rx_filter_msgq: %d", ret);
		return ret;
	}

	k_thread_create(&rx_thread, rx_stack, K_THREAD_STACK_SIZEOF(rx_stack), rx_thread_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(4), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&rx_thread, "can_rx");
	k_thread_create(&tx_thread, tx_stack, K_THREAD_STACK_SIZEOF(tx_stack), tx_thread_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(6), K_FP_REGS, K_NO_WAIT);
	k_thread_name_set(&tx_thread, "can_tx");

	LOG_INF("CAN node %u: cmd 0x%03x, telem 0x%03x, heartbeat 0x%03x @ %u bit/s", node,
		MC_CAN_ID_CMD_BASE + node, MC_CAN_ID_TELEM_BASE + node, MC_CAN_ID_HB_BASE + node,
		MC_CAN_BITRATE);
	return 0;
}

void can_if_get_stats(struct can_if_stats *st)
{
	K_SPINLOCK(&stats_lock) {
		*st = stats;
	}
}
