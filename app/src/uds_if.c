/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>

#include <zephyr/canbus/isotp.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "uds/uds_server.h"
#include "uds_app.h"
#include "uds_flash.h"
#include "uds_if.h"

LOG_MODULE_REGISTER(uds_if, LOG_LEVEL_INF);

/* Largest ISO-TP message on classic CAN without the escape sequence. */
#define UDS_MAX_REQ 4095U
#define UDS_MAX_RSP 128U
#define UDS_STACK 3072
#define UDS_POLL_MS 20
#define UDS_CF_WAIT_MS 2000

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

static const struct isotp_msg_id rx_addr = {
	.std_id = CONFIG_MOTOR_UDS_RX_ID,
	.dl = 8,
};
static const struct isotp_msg_id tx_addr = {
	.std_id = CONFIG_MOTOR_UDS_TX_ID,
	.dl = 8,
};

static struct isotp_recv_ctx rx_ctx;
static struct isotp_send_ctx tx_ctx;
static struct isotp_fc_opts fc_opts;

static struct uds_server srv;
static struct uds_cfg cfg;
static struct uds_ops ops;
static K_MUTEX_DEFINE(srv_lock);
static uint32_t isotp_rx_err;
static uint32_t isotp_tx_err;

static uint8_t req_buf[UDS_MAX_REQ];
static uint8_t rsp_buf[UDS_MAX_RSP];

K_THREAD_STACK_DEFINE(uds_stack, UDS_STACK);
static struct k_thread uds_thread;

static uint32_t rng_state;

/* Seed source for SecurityAccess. A xorshift generator seeded from the
 * cycle counter: unpredictable enough for the demo, not for security.
 */
static uint32_t random32(void *ctx)
{
	ARG_UNUSED(ctx);
	uint32_t x = rng_state ^ k_cycle_get_32();

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	rng_state = x;
	return x;
}

/* Receive one complete ISO-TP message into req_buf. Returns its length or
 * a negative ISOTP_* code (ISOTP_RECV_TIMEOUT when nothing arrived within
 * first_wait).
 *
 * isotp_recv_net() hands over a segmented message block by block, each
 * with the number of bytes still to come. If the ISO-TP layer aborts a
 * message (wrong sequence number, N_Cr timeout) while nobody is waiting,
 * the next buffer already belongs to a new message; the remaining-length
 * bookkeeping detects that and restarts with it.
 */
static int recv_msg(k_timeout_t first_wait)
{
	struct net_buf *buf;
	k_timeout_t timeout = first_wait;
	size_t total = 0U;
	int rem_prev = -1;

	while (true) {
		const int rem = isotp_recv_net(&rx_ctx, &buf, timeout);

		if (rem < 0) {
			return rem;
		}
		const size_t blen = net_buf_frags_len(buf);

		if (rem_prev >= 0 && (size_t)rem_prev != blen + (size_t)rem) {
			isotp_rx_err++;
			total = 0U;
		}
		for (struct net_buf *frag = buf; frag != NULL; frag = frag->frags) {
			const size_t n = MIN((size_t)frag->len, sizeof(req_buf) - total);

			memcpy(&req_buf[total], frag->data, n);
			total += n;
		}
		net_buf_unref(buf);
		if (rem == 0) {
			return (int)total;
		}
		rem_prev = rem;
		timeout = K_MSEC(UDS_CF_WAIT_MS);
	}
}

static void send_rsp(size_t len)
{
	if (len == 0U) {
		return;
	}
	const int ret = isotp_send(&tx_ctx, can_dev, rsp_buf, len, &tx_addr, &rx_addr, NULL, NULL);

	if (ret != ISOTP_N_OK) {
		isotp_tx_err++;
		LOG_WRN("isotp_send: %d", ret);
	}
}

static void uds_thread_fn(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	while (true) {
		const int n = recv_msg(K_MSEC(UDS_POLL_MS));
		size_t len;

		if (n == ISOTP_RECV_TIMEOUT) {
			k_mutex_lock(&srv_lock, K_FOREVER);
			uds_server_tick(&srv, k_uptime_get_32());
			k_mutex_unlock(&srv_lock);
			continue;
		}
		if (n < 0) {
			isotp_rx_err++;
			LOG_WRN("isotp receive error %d", n);
			continue;
		}

		k_mutex_lock(&srv_lock, K_FOREVER);
		len = uds_server_process(&srv, req_buf, (size_t)n, rsp_buf, sizeof(rsp_buf),
					 k_uptime_get_32());
		k_mutex_unlock(&srv_lock);
		send_rsp(len);

		/* long job: one step per iteration, 0x78 while it runs */
		while (true) {
			k_mutex_lock(&srv_lock, K_FOREVER);
			const bool busy = uds_server_busy(&srv);

			len = busy ? uds_server_continue(&srv, rsp_buf, sizeof(rsp_buf),
							 k_uptime_get_32())
				   : 0U;
			k_mutex_unlock(&srv_lock);
			if (!busy) {
				break;
			}
			send_rsp(len);

			/* a request that arrives while the job runs is answered
			 * with busyRepeatRequest (0x21) by the server */
			const int m = recv_msg(K_NO_WAIT);

			if (m > 0) {
				k_mutex_lock(&srv_lock, K_FOREVER);
				len = uds_server_process(&srv, req_buf, (size_t)m, rsp_buf,
							 sizeof(rsp_buf), k_uptime_get_32());
				k_mutex_unlock(&srv_lock);
				send_rsp(len);
			} else if (m != ISOTP_RECV_TIMEOUT) {
				isotp_rx_err++;
			}
		}

		k_mutex_lock(&srv_lock, K_FOREVER);
		const enum uds_reset_type reset = uds_server_take_reset(&srv);

		if (reset != UDS_RESET_NONE) {
			uds_app_reset(reset);
			uds_server_init(&srv, &cfg, &ops, k_uptime_get_32());
		}
		k_mutex_unlock(&srv_lock);
	}
}

int uds_if_init(void)
{
	int ret;

	if (!device_is_ready(can_dev)) {
		return -ENODEV;
	}
	uds_default_cfg(&cfg);
	ret = uds_flash_init(&cfg);
	if (ret != 0) {
		LOG_ERR("slot 2 not available (%d)", ret);
		return ret;
	}
	memset(&ops, 0, sizeof(ops));
	uds_app_fill_ops(&ops);
	ops.erase_block = uds_flash_erase_block;
	ops.write = uds_flash_write;
	ops.write_done = uds_flash_write_done;
	ops.read = uds_flash_read;
	ops.random32 = random32;
	rng_state = k_cycle_get_32() | 1U;
	uds_server_init(&srv, &cfg, &ops, k_uptime_get_32());

	uds_app_fc_opts(&fc_opts.bs, &fc_opts.stmin);
	ret = isotp_bind(&rx_ctx, can_dev, &rx_addr, &tx_addr, &fc_opts, K_NO_WAIT);
	if (ret != ISOTP_N_OK) {
		LOG_ERR("isotp_bind: %d", ret);
		return -EIO;
	}

	k_thread_create(&uds_thread, uds_stack, K_THREAD_STACK_SIZEOF(uds_stack), uds_thread_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(7), 0, K_NO_WAIT);
	k_thread_name_set(&uds_thread, "uds");

	LOG_INF("UDS server: request 0x%03x, response 0x%03x, BS %u, STmin 0x%02x, "
		"slot 2 at 0x%08x, %u bytes", CONFIG_MOTOR_UDS_RX_ID, CONFIG_MOTOR_UDS_TX_ID,
		fc_opts.bs, fc_opts.stmin, cfg.slot_addr, cfg.slot_size);
	return 0;
}

void uds_if_get_status(struct uds_if_status *st)
{
	k_mutex_lock(&srv_lock, K_FOREVER);
	st->session = (uint8_t)srv.session;
	st->unlocked = srv.unlocked;
	st->slot_state = (uint8_t)srv.slot_state;
	st->img_len = srv.img_len;
	st->img_crc = srv.img_crc;
	st->n_req = srv.n_req;
	st->n_pos = srv.n_pos;
	st->n_neg = srv.n_neg;
	st->n_rcrrp = srv.n_rcrrp;
	st->n_s3_timeouts = srv.n_s3_timeouts;
	k_mutex_unlock(&srv_lock);
	st->bs = fc_opts.bs;
	st->stmin = fc_opts.stmin;
	st->isotp_rx_err = isotp_rx_err;
	st->isotp_tx_err = isotp_tx_err;
}
