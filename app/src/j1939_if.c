/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include "fw_version.h"
#include "j1939/j1939_diag.h"
#include "j1939_if.h"
#include "motor.h"
#include "motorctl/fault.h"
#ifdef CONFIG_MOTOR_UDS
#include "uds_app.h"
#endif

LOG_MODULE_REGISTER(j1939_if, LOG_LEVEL_INF);

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

CAN_MSGQ_DEFINE(j1939_msgq, 16);

#define J1939_STACK 2048
#define FAULT_POLL_MS 10U
#define CLAIM_WAIT_MS 250U
#define MSG_MAX J1939_TP_TX_BUF

K_THREAD_STACK_DEFINE(j1939_stack, J1939_STACK);
static struct k_thread j1939_thread;

static const struct j1939_diag_map fault_map[] = {
	{MC_FAULT_OVERCURRENT, J1939_SPN_MC_OVERCURRENT, 6U, J1939_DIAG_LAMP_RED},
	{MC_FAULT_STALL, J1939_SPN_MC_STALL, 7U, J1939_DIAG_LAMP_AMBER},
	{MC_FAULT_UNDERVOLTAGE, J1939_SPN_BATTERY_POTENTIAL, 1U, J1939_DIAG_LAMP_AMBER},
	{MC_FAULT_OVERVOLTAGE, J1939_SPN_BATTERY_POTENTIAL, 0U, J1939_DIAG_LAMP_AMBER},
	{MC_FAULT_CMD_TIMEOUT, J1939_SPN_MC_CMD_TIMEOUT, 9U, J1939_DIAG_LAMP_AMBER},
	{MC_FAULT_SENSOR, J1939_SPN_MC_CURRENT_SENSE, 13U, J1939_DIAG_LAMP_AMBER},
};

/* Placeholder NAME: no manufacturer code is claimed (0), identity from
 * Kconfig, not arbitrary-address capable.
 */
static const struct j1939_name our_name = {
	.identity = CONFIG_MOTOR_J1939_IDENTITY,
	.mfr_code = 0U,
	.ecu_inst = 0U,
	.func_inst = 0U,
	.function = 0xFEU,
	.veh_sys = 0U,
	.veh_sys_inst = 0U,
	.ind_group = 0U,
	.arbitrary = false,
};

static struct j1939_tp_tx bam_tx;
static struct j1939_tp_tx cmdt_tx;
static struct j1939_diag diag;
static struct j1939_if_stats stats;
static struct k_spinlock stats_lock;
static uint8_t sa = CONFIG_MOTOR_J1939_SA;
static uint64_t name_raw;
static bool claimed;
static bool lost;
static uint32_t claim_at;

static uint32_t now_ms(void)
{
	return k_uptime_get_32();
}

/* Transport reference clock: uptime rounded up to the next millisecond.
 * now_ms() truncates, so a BAM gap or T3 counted from a truncated send
 * time could be up to 1 ms short (j1939_tp_tx_set_clock()).
 */
static uint32_t now_ms_ceil(void)
{
	return (uint32_t)k_ticks_to_ms_ceil64(k_uptime_ticks());
}

static uint64_t now_us(void)
{
	return k_ticks_to_us_floor64(k_uptime_ticks());
}

static void minmax(uint32_t v, uint32_t *n, uint32_t *lo, uint32_t *hi)
{
	if (*n == 0U || v < *lo) {
		*lo = v;
	}
	if (*n == 0U || v > *hi) {
		*hi = v;
	}
	(*n)++;
}

/* Timing record on the firmware clock (struct j1939_if_stats), taken after
 * a send returned: motor status periods, gaps between the frames of a BAM,
 * and RTS -> Abort (timeout).
 */
static void note_tx(uint32_t can_id, const uint8_t data[8])
{
	static uint64_t last_status_us, last_bam_us, rts_us;
	struct j1939_id id;
	const uint64_t t = now_us();

	j1939_id_decode(can_id, &id);
	K_SPINLOCK(&stats_lock) {
		if (id.pgn == J1939_PGN_MC_STATUS) {
			if (last_status_us != 0U) {
				minmax((uint32_t)(t - last_status_us), &stats.status_periods,
				       &stats.status_period_min_us, &stats.status_period_max_us);
			}
			last_status_us = t;
		} else if (id.da == J1939_ADDR_GLOBAL &&
			   (id.pgn == J1939_PGN_TP_CM || id.pgn == J1939_PGN_TP_DT)) {
			if (id.pgn == J1939_PGN_TP_DT) {
				minmax((uint32_t)(t - last_bam_us), &stats.bam_gaps,
				       &stats.bam_gap_min_us, &stats.bam_gap_max_us);
			}
			last_bam_us = t;
		} else if (id.pgn == J1939_PGN_TP_CM && data[0] == J1939_TP_RTS) {
			rts_us = t;
		} else if (id.pgn == J1939_PGN_TP_CM && data[0] == J1939_TP_ABORT &&
			   data[1] == J1939_ABORT_TIMEOUT && rts_us != 0U) {
			stats.t3_last_us = (uint32_t)(t - rts_us);
			stats.t3_aborts++;
		}
	}
}

static void tx_done(const struct device *dev, int error, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);
	K_SPINLOCK(&stats_lock) {
		if (error == 0) {
			stats.tx_ok++;
		} else {
			stats.tx_err++;
		}
	}
}

/* Asynchronous send: returns once the frame is queued (the controller has
 * one transmit slot, so a frame waits here until the previous one left).
 */
static int send_frame(void *ctx, uint32_t can_id, const uint8_t data[8])
{
	ARG_UNUSED(ctx);
	struct can_frame f = {.id = can_id, .dlc = 8U, .flags = CAN_FRAME_IDE};

	memcpy(f.data, data, 8);
	const int ret = can_send(can_dev, &f, K_MSEC(20), tx_done, NULL);

	if (ret != 0) {
		K_SPINLOCK(&stats_lock) {
			stats.tx_err++;
		}
	} else {
		note_tx(can_id, data);
	}
	return ret;
}

/* Synchronous send for BAM packets: returns once the frame has left the
 * controller, so the next packet is timed from the real transmit time
 * (j1939_tp_tx_set_clock) and stays >= the BAM gap apart on the bus.
 */
static int send_frame_sync(void *ctx, uint32_t can_id, const uint8_t data[8])
{
	ARG_UNUSED(ctx);
	struct can_frame f = {.id = can_id, .dlc = 8U, .flags = CAN_FRAME_IDE};

	memcpy(f.data, data, 8);
	const int ret = can_send(can_dev, &f, K_MSEC(20), NULL, NULL);

	K_SPINLOCK(&stats_lock) {
		if (ret == 0) {
			stats.tx_ok++;
		} else {
			stats.tx_err++;
		}
	}
	if (ret == 0) {
		note_tx(can_id, data);
	}
	return ret;
}

static void send_single(uint32_t pgn, uint8_t prio, uint8_t src, uint8_t da,
			const uint8_t *data, size_t len)
{
	uint8_t d[8];
	const struct j1939_id id = {.prio = prio, .pgn = pgn, .sa = src, .da = da};

	memset(d, 0xFF, sizeof(d));
	memcpy(d, data, len > 8U ? 8U : len);
	(void)send_frame(NULL, j1939_id_encode(&id), d);
}

/* Send a message of any length: one frame up to 8 bytes, otherwise BAM
 * (global destination) or RTS/CTS. Returns false if the sender was busy.
 */
static bool send_msg(uint32_t pgn, uint8_t prio, uint8_t da, const uint8_t *data, size_t len)
{
	if (!claimed) {
		return true;
	}
	if (len <= 8U) {
		send_single(pgn, prio, sa, da, data, len);
		return true;
	}
	struct j1939_tp_tx *tp = (da == J1939_ADDR_GLOBAL) ? &bam_tx : &cmdt_tx;

	if (j1939_tp_tx_start(tp, pgn, sa, da, data, len, now_ms()) != 0) {
		K_SPINLOCK(&stats_lock) {
			stats.tp_busy++;
		}
		return false;
	}
	return true;
}

static void send_address_claim(uint8_t src)
{
	uint8_t d[8];

	sys_put_le64(name_raw, d);
	send_single(J1939_PGN_ADDRESS_CLAIMED, J1939_PRIO_DEFAULT, src, J1939_ADDR_GLOBAL, d, 8U);
}

static void send_ack(uint8_t control, uint8_t to, uint32_t pgn)
{
	uint8_t d[8] = {control, 0xFF, 0xFF, 0xFF, to, 0, 0, 0};

	d[5] = (uint8_t)(pgn & 0xFFU);
	d[6] = (uint8_t)((pgn >> 8) & 0xFFU);
	d[7] = (uint8_t)((pgn >> 16) & 0xFFU);
	if (claimed) {
		send_single(J1939_PGN_ACK, J1939_PRIO_DEFAULT, sa, J1939_ADDR_GLOBAL, d, 8U);
	}
	K_SPINLOCK(&stats_lock) {
		if (control == 0U) {
			stats.acks++;
		} else {
			stats.nacks++;
		}
	}
}

static size_t build_soft(uint8_t *buf, size_t cap)
{
	const int n = snprintf((char *)&buf[1], cap - 1U, "motor-controller-firmware*%s*",
			       FW_VERSION);

	buf[0] = 2U; /* number of software identification fields */
	return 1U + (size_t)n;
}

static size_t build_ci(uint8_t *buf, size_t cap)
{
#ifdef CONFIG_MOTOR_UDS
	const char *serial = uds_app_serial();
#else
	const char *serial = "0";
#endif
	const int n = snprintf((char *)buf, cap, "MCFW*MC-DRV8871-G474*%s*1*", serial);

	return (size_t)n;
}

static size_t build_status(uint8_t *buf)
{
	struct mc_ctrl_status s;

	motor_get_status(&s);
	const float sp = (s.speed_rpm - J1939_MCS_SPEED_OFS) / J1939_MCS_SPEED_RES;
	const float cu = (s.i_hat - J1939_MCS_CURRENT_OFS) / J1939_MCS_CURRENT_RES;
	const float vm = s.vm / J1939_MCS_VM_RES;

	sys_put_le16((uint16_t)CLAMP(sp + 0.5f, 0.0f, 64255.0f), &buf[0]);
	sys_put_le16((uint16_t)CLAMP(cu + 0.5f, 0.0f, 64255.0f), &buf[2]);
	sys_put_le16((uint16_t)CLAMP(vm + 0.5f, 0.0f, 64255.0f), &buf[4]);
	buf[6] = (uint8_t)(((uint8_t)s.state << 4) | ((uint8_t)s.mode & 0x0FU));
	buf[7] = (uint8_t)s.faults;
	return 8U;
}

static uint32_t current_faults(void)
{
	struct mc_ctrl_status s;

	motor_get_status(&s);
	return s.faults;
}

static bool send_dm1(void)
{
	uint8_t buf[2U + 4U * J1939_DIAG_MAX];
	const int n = j1939_diag_dm1(&diag, buf, sizeof(buf));

	if (n < 0) {
		return true;
	}
	const bool ok = send_msg(J1939_PGN_DM1, J1939_PRIO_DEFAULT, J1939_ADDR_GLOBAL, buf, n);

	if (ok && claimed) {
		K_SPINLOCK(&stats_lock) {
			stats.dm1_sent++;
		}
	}
	return ok;
}

static void handle_request(uint32_t pgn, uint8_t from, bool global)
{
	static uint8_t buf[MSG_MAX];
	const uint8_t dest = global ? J1939_ADDR_GLOBAL : from;
	size_t len = 0U;
	int n;

	K_SPINLOCK(&stats_lock) {
		stats.requests++;
	}
	switch (pgn) {
	case J1939_PGN_ADDRESS_CLAIMED:
		send_address_claim(claimed || !lost ? sa : J1939_ADDR_NULL);
		return;
	case J1939_PGN_DM1:
		n = j1939_diag_dm1(&diag, buf, sizeof(buf));
		len = n > 0 ? (size_t)n : 0U;
		break;
	case J1939_PGN_DM2:
		n = j1939_diag_dm2(&diag, buf, sizeof(buf));
		len = n > 0 ? (size_t)n : 0U;
		break;
	case J1939_PGN_SOFT:
		len = build_soft(buf, sizeof(buf));
		break;
	case J1939_PGN_CI:
		len = build_ci(buf, sizeof(buf));
		break;
	case J1939_PGN_MC_STATUS:
		len = build_status(buf);
		break;
	case J1939_PGN_DM11: {
		const uint32_t left = motor_clear_faults();

		(void)j1939_diag_update(&diag, left);
		if (!global) {
			send_ack(left == 0U ? 0U : 1U, from, pgn);
		}
		return;
	}
	case J1939_PGN_DM3:
		j1939_diag_clear_previous(&diag);
		if (!global) {
			send_ack(0U, from, pgn);
		}
		return;
	default:
		if (!global) {
			send_ack(1U, from, pgn);
		}
		return;
	}
	(void)send_msg(pgn, J1939_PRIO_DEFAULT, dest, buf, len);
}

static void handle_frame(const struct can_frame *f, uint32_t now)
{
	struct j1939_id id;

	if ((f->flags & CAN_FRAME_IDE) == 0U || f->dlc < 3U) {
		return;
	}
	j1939_id_decode(f->id, &id);
	K_SPINLOCK(&stats_lock) {
		stats.rx++;
	}
	switch (id.pgn) {
	case J1939_PGN_REQUEST: {
		const uint32_t pgn = (uint32_t)f->data[0] | ((uint32_t)f->data[1] << 8) |
				     ((uint32_t)f->data[2] << 16);

		if ((id.da == sa || id.da == J1939_ADDR_GLOBAL) && (claimed || !lost)) {
			handle_request(pgn, id.sa, id.da == J1939_ADDR_GLOBAL);
		} else if (lost && id.da == J1939_ADDR_GLOBAL &&
			   pgn == J1939_PGN_ADDRESS_CLAIMED) {
			/* without an address, still answer with Cannot Claim */
			handle_request(pgn, id.sa, true);
		}
		break;
	}
	case J1939_PGN_TP_CM:
		if (id.da != sa || f->dlc < 8U || !claimed) {
			break;
		}
		if (f->data[0] == J1939_TP_RTS) {
			uint8_t d[8];
			const uint32_t pgn = (uint32_t)f->data[5] | ((uint32_t)f->data[6] << 8) |
					     ((uint32_t)f->data[7] << 16);
			const struct j1939_id aid = {.prio = 7U,
						     .pgn = J1939_PGN_TP_CM,
						     .sa = sa,
						     .da = id.sa};

			/* this node does not receive multi-packet messages */
			j1939_tp_abort_payload(J1939_ABORT_RESOURCES, pgn, d);
			(void)send_frame(NULL, j1939_id_encode(&aid), d);
			K_SPINLOCK(&stats_lock) {
				stats.rts_refused++;
			}
		} else {
			j1939_tp_tx_on_cm(&cmdt_tx, id.sa, f->data, now);
		}
		break;
	case J1939_PGN_ADDRESS_CLAIMED:
		if (id.sa == sa && f->dlc == 8U && !lost) {
			const uint64_t theirs = sys_get_le64(f->data);

			if (theirs == name_raw) {
				break;
			}
			if (name_raw < theirs) {
				send_address_claim(sa); /* we win: defend the address */
			} else {
				claimed = false;
				lost = true;
				send_address_claim(J1939_ADDR_NULL); /* cannot claim */
				LOG_WRN("J1939 address 0x%02x lost to NAME 0x%016llx", sa,
					(unsigned long long)theirs);
			}
		}
		break;
	default:
		break;
	}
}

static uint32_t until(uint32_t t, uint32_t now)
{
	return ((int32_t)(t - now) > 0) ? t - now : 0U;
}

static void j1939_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);
	uint32_t now = now_ms();
	uint32_t next_dm1 = 0U;
	uint32_t next_status = 0U;
	uint32_t next_poll = now;
	uint32_t last_change_dm1 = now - CONFIG_MOTOR_J1939_DM1_PERIOD_MS;
	bool change_pending = false;
	bool dm1_retry = false;

	name_raw = j1939_name_pack(&our_name);
	send_address_claim(sa);
	claim_at = now + CLAIM_WAIT_MS;

	while (true) {
		struct can_frame f;
		uint32_t wait = until(next_poll, now);

		if (!claimed && !lost) {
			wait = MIN(wait, until(claim_at, now));
		}
		if (claimed) {
			wait = MIN(wait, until(next_status, now));
			wait = MIN(wait, until(next_dm1, now));
			wait = MIN(wait, j1939_tp_tx_next_ms(&bam_tx, now));
			wait = MIN(wait, j1939_tp_tx_next_ms(&cmdt_tx, now));
		}
		if (k_msgq_get(&j1939_msgq, &f, K_MSEC(wait)) == 0) {
			now = now_ms();
			handle_frame(&f, now);
		}
		now = now_ms();

		if (!claimed && !lost && (int32_t)(now - claim_at) >= 0) {
			claimed = true;
			next_dm1 = now;
			next_status = now;
			LOG_INF("J1939 address 0x%02x claimed", sa);
		}

		if ((int32_t)(now - next_poll) >= 0) {
			next_poll = now + FAULT_POLL_MS;
			if (j1939_diag_update(&diag, current_faults())) {
				change_pending = true;
				K_SPINLOCK(&stats_lock) {
					stats.dm1_changes++;
				}
			}
		}
		if (!claimed) {
			continue;
		}

		(void)j1939_tp_tx_poll(&bam_tx, now);
		(void)j1939_tp_tx_poll(&cmdt_tx, now);

		/* DM1 on a change of the active set, at most once per period */
		if (change_pending &&
		    (now - last_change_dm1) >= CONFIG_MOTOR_J1939_DM1_PERIOD_MS) {
			if (send_dm1()) {
				change_pending = false;
				last_change_dm1 = now;
			}
		}
		if ((int32_t)(now - next_dm1) >= 0 || dm1_retry) {
			if ((int32_t)(now - next_dm1) >= 0) {
				next_dm1 += CONFIG_MOTOR_J1939_DM1_PERIOD_MS;
				if ((int32_t)(now - next_dm1) >= 0) {
					next_dm1 = now + CONFIG_MOTOR_J1939_DM1_PERIOD_MS;
				}
			}
			dm1_retry = !send_dm1();
		}
		if ((int32_t)(now - next_status) >= 0) {
			uint8_t d[8];

			next_status += CONFIG_MOTOR_J1939_STATUS_PERIOD_MS;
			if ((int32_t)(now - next_status) >= 0) {
				next_status = now + CONFIG_MOTOR_J1939_STATUS_PERIOD_MS;
			}
			(void)build_status(d);
			send_single(J1939_PGN_MC_STATUS, J1939_PRIO_DEFAULT, sa, J1939_ADDR_GLOBAL,
				    d, 8U);
			K_SPINLOCK(&stats_lock) {
				stats.status_sent++;
			}
		}
		/* a DM1 BAM may have been started just now: send nothing late */
		(void)j1939_tp_tx_poll(&bam_tx, now);
		(void)j1939_tp_tx_poll(&cmdt_tx, now);
	}
}

static int add_filter(uint32_t pgn_with_ps)
{
	const struct can_filter filter = {
		.id = pgn_with_ps << 8,
		.mask = 0x3FFFFU << 8,
		.flags = CAN_FILTER_IDE,
	};
	const int ret = can_add_rx_filter_msgq(can_dev, &j1939_msgq, &filter);

	if (ret < 0) {
		LOG_ERR("J1939 filter 0x%05x: %d", pgn_with_ps, ret);
	}
	return ret;
}

int j1939_if_init(void)
{
	int ret;

	if (!device_is_ready(can_dev)) {
		return -ENODEV;
	}
	j1939_diag_init(&diag, fault_map, ARRAY_SIZE(fault_map));
	j1939_tp_tx_init(&bam_tx, send_frame_sync, NULL, CONFIG_MOTOR_J1939_BAM_GAP_MS);
	j1939_tp_tx_set_clock(&bam_tx, now_ms_ceil);
	j1939_tp_tx_init(&cmdt_tx, send_frame, NULL, CONFIG_MOTOR_J1939_BAM_GAP_MS);
	j1939_tp_tx_set_clock(&cmdt_tx, now_ms_ceil);

	ret = add_filter(J1939_PGN_REQUEST | sa);
	if (ret >= 0) {
		ret = add_filter(J1939_PGN_REQUEST | J1939_ADDR_GLOBAL);
	}
	if (ret >= 0) {
		ret = add_filter(J1939_PGN_TP_CM | sa);
	}
	if (ret >= 0) {
		ret = add_filter(J1939_PGN_ADDRESS_CLAIMED | J1939_ADDR_GLOBAL);
	}
	if (ret < 0) {
		return ret;
	}
	k_thread_create(&j1939_thread, j1939_stack, K_THREAD_STACK_SIZEOF(j1939_stack),
			j1939_thread_fn, NULL, NULL, NULL, K_PRIO_PREEMPT(7), 0, K_NO_WAIT);
	k_thread_name_set(&j1939_thread, "j1939");
	LOG_INF("J1939 node: SA 0x%02x, DM1 every %u ms, status PGN %u every %u ms", sa,
		CONFIG_MOTOR_J1939_DM1_PERIOD_MS, J1939_PGN_MC_STATUS,
		CONFIG_MOTOR_J1939_STATUS_PERIOD_MS);
	return 0;
}

void j1939_if_get_stats(struct j1939_if_stats *st)
{
	K_SPINLOCK(&stats_lock) {
		*st = stats;
	}
	st->sa = sa;
	st->claimed = claimed;
	st->lost_address = lost;
	st->active_dtcs = (uint32_t)j1939_diag_active_count(&diag);
	st->bam = bam_tx.stats;
	st->cmdt = cmdt_tx.stats;
}
