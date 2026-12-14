/*
 * ISO-TP framing and transport tests of the UDS server on native_sim.
 *
 * The server runs exactly as in the firmware (app/src/uds_if.c on Zephyr's
 * ISO-TP subsystem, app/src/uds_flash.c on the flash simulator) with a stub
 * application. The test plays the tester on the same loopback CAN
 * controller: it sends raw CAN frames to 0x7E0 and records every frame the
 * server sends on 0x7E8 with its time stamp, so single, first, consecutive
 * and flow-control frames are checked byte by byte.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>

#include <zephyr/canbus/isotp.h>
#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "uds/uds_server.h"
#include "uds_if.h"
#include "uds_stub.h"

#define RX_ID 0x7E0U /* server request ID */
#define TX_ID 0x7E8U /* server response ID */
#define PAD 0xCCU

static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

struct rec_frame {
	struct can_frame f;
	int64_t t_ms;
};

K_MSGQ_DEFINE(rx_q, sizeof(struct rec_frame), 256, 4);

static void rx_cb(const struct device *dev, struct can_frame *frame, void *user)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user);
	struct rec_frame r = {.f = *frame, .t_ms = k_uptime_get()};

	(void)k_msgq_put(&rx_q, &r, K_NO_WAIT);
}

static void *suite_setup(void)
{
	const struct can_filter filter = {.id = TX_ID, .mask = CAN_STD_ID_MASK, .flags = 0U};

	zassert_true(device_is_ready(can_dev));
	zassert_ok(can_set_mode(can_dev, CAN_MODE_LOOPBACK));
	zassert_ok(can_start(can_dev));
	zassert_true(can_add_rx_filter(can_dev, rx_cb, NULL, &filter) >= 0);
	zassert_ok(uds_if_init());
	return NULL;
}

static void before(void *f)
{
	ARG_UNUSED(f);
	/* back to the default session between tests (S3 would do it too) */
	k_msgq_purge(&rx_q);
	uds_stub_reset_counters();
}

ZTEST_SUITE(uds_isotp, NULL, suite_setup, before, NULL, NULL);

/* ---------------------------------------------------------------------- */
/* raw frame helpers                                                      */
/* ---------------------------------------------------------------------- */

static void send_raw(const uint8_t *data, uint8_t dlc)
{
	struct can_frame f = {.id = RX_ID, .dlc = dlc, .flags = 0U};

	memcpy(f.data, data, dlc);
	zassert_ok(can_send(can_dev, &f, K_MSEC(100), NULL, NULL));
}

#define SEND(...)                                                                              \
	send_raw((const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

static bool get_frame(struct rec_frame *r, int timeout_ms)
{
	return k_msgq_get(&rx_q, r, K_MSEC(timeout_ms)) == 0;
}

static void expect_frame(struct rec_frame *r, const uint8_t *exp, size_t n)
{
	zassert_true(get_frame(r, 500), "no frame from the server");
	zassert_equal(r->f.id, TX_ID);
	zassert_equal(r->f.dlc, 8U, "server frames are padded to 8 bytes");
	if (memcmp(r->f.data, exp, n) != 0) {
		zassert_unreachable("got %02x %02x %02x %02x %02x", r->f.data[0], r->f.data[1],
				    r->f.data[2], r->f.data[3], r->f.data[4]);
	}
	for (size_t i = n; i < 8U; i++) {
		zassert_equal(r->f.data[i], PAD, "padding byte %u", (unsigned int)i);
	}
}

#define EXPECT(r, ...)                                                                         \
	expect_frame(r, (const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

static void expect_silence(int ms)
{
	struct rec_frame r = {0};
	const bool got = get_frame(&r, ms);

	zassert_false(got, "unexpected frame %02x %02x %02x", r.f.data[0], r.f.data[1],
		      r.f.data[2]);
}

/* Send a segmented request; check the server's flow control. */
static void send_segmented(const uint8_t *msg, size_t len, uint8_t exp_bs, uint8_t exp_stmin,
			   uint32_t *n_fc)
{
	struct rec_frame r;
	uint8_t f[8];
	size_t pos = 6U;
	uint8_t sn = 1U;
	uint32_t in_block = 0U;

	f[0] = (uint8_t)(0x10U | (len >> 8));
	f[1] = (uint8_t)len;
	memcpy(&f[2], msg, 6U);
	send_raw(f, 8U);
	EXPECT(&r, 0x30, exp_bs, exp_stmin);
	*n_fc = 1U;

	while (pos < len) {
		const size_t n = MIN(7U, len - pos);

		memset(f, PAD, sizeof(f));
		f[0] = (uint8_t)(0x20U | (sn & 0x0FU));
		memcpy(&f[1], &msg[pos], n);
		send_raw(f, 8U);
		pos += n;
		sn++;
		in_block++;
		if (exp_bs != 0U && in_block == exp_bs && pos < len) {
			EXPECT(&r, 0x30, exp_bs, exp_stmin);
			(*n_fc)++;
			in_block = 0U;
		}
	}
}

/* ---------------------------------------------------------------------- */
/* tests                                                                  */
/* ---------------------------------------------------------------------- */

ZTEST(uds_isotp, test_single_frame_padded_request_and_response)
{
	struct rec_frame r;

	SEND(0x02, 0x3E, 0x00, PAD, PAD, PAD, PAD, PAD);
	EXPECT(&r, 0x02, 0x7E, 0x00);
}

ZTEST(uds_isotp, test_single_frame_unpadded_request)
{
	struct rec_frame r;

	SEND(0x03, 0x22, 0xF1, 0x86);
	EXPECT(&r, 0x04, 0x62, 0xF1, 0x86, 0x01);
}

ZTEST(uds_isotp, test_negative_response_single_frame)
{
	struct rec_frame r;

	SEND(0x02, 0x10, 0x09);
	EXPECT(&r, 0x03, 0x7F, 0x10, 0x12);
}

ZTEST(uds_isotp, test_flow_control_and_block_size)
{
	/* 60-byte request of an unknown service: FF + 8 CFs. The server
	 * advertises BS 4 and STmin 1 ms (stub), so it sends a flow control
	 * after the FF and after the 4th CF, then NRC 0x11.
	 */
	uint8_t msg[60];
	uint32_t n_fc;
	struct rec_frame r;

	for (size_t i = 0; i < sizeof(msg); i++) {
		msg[i] = (uint8_t)(0xBA + i);
	}
	send_segmented(msg, sizeof(msg), UDS_STUB_BS, UDS_STUB_STMIN, &n_fc);
	zassert_equal(n_fc, 2U);
	EXPECT(&r, 0x03, 0x7F, 0xBA, 0x11);
}

ZTEST(uds_isotp, test_segmented_request_and_response)
{
	/* RDBI of four DIDs (9 bytes): segmented request; the 30-byte
	 * response is segmented by the server and waits for our FC. */
	const uint8_t req[] = {0x22, 0xF1, 0x86, 0xF1, 0x8C, 0xF1, 0x95, 0x01, 0x00};
	uint8_t rsp[64];
	uint32_t n_fc;
	struct rec_frame r;

	send_segmented(req, sizeof(req), UDS_STUB_BS, UDS_STUB_STMIN, &n_fc);
	zassert_true(get_frame(&r, 500));
	zassert_equal(r.f.data[0] & 0xF0U, 0x10U, "expected a first frame");
	const size_t len = ((size_t)(r.f.data[0] & 0x0FU) << 8) | r.f.data[1];

	memcpy(rsp, &r.f.data[2], 6U);
	expect_silence(50); /* no CF before our flow control */
	SEND(0x30, 0x00, 0x00, PAD, PAD, PAD, PAD, PAD);

	size_t pos = 6U;
	uint8_t sn = 1U;

	while (pos < len) {
		zassert_true(get_frame(&r, 500));
		zassert_equal(r.f.data[0], 0x20U | (sn & 0x0FU), "sequence number");
		const size_t n = MIN(7U, len - pos);

		memcpy(&rsp[pos], &r.f.data[1], n);
		pos += n;
		sn++;
	}
	/* 62 | F186 01 | F18C "TESTSN-01" | F195 "0.1.0" | 0100 0x04B0 */
	const char *serial = UDS_STUB_SERIAL;
	const size_t sl = strlen(serial);

	zassert_equal(len, 1U + 3U + 2U + sl + 2U + 5U + 4U);
	zassert_equal(rsp[0], 0x62U);
	zassert_equal(rsp[3], 0x01U);
	zassert_mem_equal(&rsp[6], serial, sl);
	zassert_mem_equal(&rsp[8 + sl], "0.1.0", 5);
}

ZTEST(uds_isotp, test_server_honours_tester_block_size_and_stmin)
{
	/* ask for a long response, then send FC with BS 1 and STmin 20 ms:
	 * the server must stop after each CF and space them >= 20 ms. */
	const uint8_t req[] = {0x22, 0xF1, 0x8C, 0xF1, 0x95, 0xF1, 0xA0, 0x01, 0x00};
	uint32_t n_fc;
	struct rec_frame r, prev;

	send_segmented(req, sizeof(req), UDS_STUB_BS, UDS_STUB_STMIN, &n_fc);
	zassert_true(get_frame(&r, 500));
	const size_t len = ((size_t)(r.f.data[0] & 0x0FU) << 8) | r.f.data[1];
	const size_t n_cf = (len - 6U + 6U) / 7U;

	zassert_true(n_cf >= 3U);
	for (size_t i = 0; i < n_cf; i++) {
		SEND(0x30, 0x01, 0x14);
		zassert_true(get_frame(&r, 500), "CF %u", (unsigned int)i);
		zassert_equal(r.f.data[0], 0x20U | ((i + 1U) & 0x0FU));
		if (i < n_cf - 1U) {
			expect_silence(40); /* waits for the next FC (BS = 1) */
		}
		prev = r;
	}
	ARG_UNUSED(prev);

	/* BS 0, STmin 20 ms: all CFs in one block, spaced by >= 20 ms */
	send_segmented(req, sizeof(req), UDS_STUB_BS, UDS_STUB_STMIN, &n_fc);
	zassert_true(get_frame(&r, 500));
	SEND(0x30, 0x00, 0x14);
	zassert_true(get_frame(&prev, 500));
	for (size_t i = 1; i < n_cf; i++) {
		zassert_true(get_frame(&r, 500));
		zassert_true(r.t_ms - prev.t_ms >= 20, "CF gap %d ms", (int)(r.t_ms - prev.t_ms));
		prev = r;
	}
}

ZTEST(uds_isotp, test_wrong_sequence_number_drops_the_message)
{
	struct rec_frame r;

	SEND(0x10, 0x09, 0x22, 0xF1, 0x86, 0xF1, 0x8C, 0xF1);
	EXPECT(&r, 0x30, UDS_STUB_BS, UDS_STUB_STMIN);
	SEND(0x22, 0x95, 0x01, 0x00, PAD, PAD, PAD, PAD); /* SN 2 instead of 1 */
	expect_silence(200);
	/* the server is ready for the next request */
	SEND(0x02, 0x3E, 0x00);
	EXPECT(&r, 0x02, 0x7E, 0x00);
}

ZTEST(uds_isotp, test_missing_consecutive_frame_times_out)
{
	struct rec_frame r;
	struct uds_if_status st;

	uds_if_get_status(&st);
	const uint32_t err0 = st.isotp_rx_err;

	SEND(0x10, 0x09, 0x22, 0xF1, 0x86, 0xF1, 0x8C, 0xF1);
	EXPECT(&r, 0x30, UDS_STUB_BS, UDS_STUB_STMIN);
	k_msleep(CONFIG_ISOTP_CR_TIMEOUT + 200); /* N_Cr expires */
	uds_if_get_status(&st);
	zassert_equal(st.isotp_rx_err, err0 + 1U);
	expect_silence(10);
	SEND(0x02, 0x3E, 0x00);
	EXPECT(&r, 0x02, 0x7E, 0x00);
}

/* ---------------------------------------------------------------------- */
/* through the Zephyr ISO-TP API as tester                                */
/* ---------------------------------------------------------------------- */

static const struct isotp_msg_id t_tx = {.std_id = RX_ID, .dl = 8};
static const struct isotp_msg_id t_rx = {.std_id = TX_ID, .dl = 8};
static struct isotp_recv_ctx t_rctx;
static struct isotp_send_ctx t_sctx;
static uint8_t t_rsp[64];

static void tester_bind(void)
{
	const struct isotp_fc_opts fc = {.bs = 0, .stmin = 0};

	zassert_equal(isotp_bind(&t_rctx, can_dev, &t_rx, &t_tx, &fc, K_NO_WAIT), ISOTP_N_OK);
}

/* Send a request; return the final response length (0x78 are counted). */
static int transact(const uint8_t *req, size_t len, uint32_t *n_pending)
{
	zassert_equal(isotp_send(&t_sctx, can_dev, req, len, &t_tx, &t_rx, NULL, NULL),
		      ISOTP_N_OK);
	while (true) {
		const int n = isotp_recv(&t_rctx, t_rsp, sizeof(t_rsp), K_MSEC(3000));

		zassert_true(n > 0, "no response (%d)", n);
		if (n == 3 && t_rsp[0] == 0x7FU && t_rsp[2] == 0x78U) {
			if (n_pending != NULL) {
				(*n_pending)++;
			}
			continue;
		}
		return n;
	}
}

#define T(...) transact((const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}), NULL)

static uint8_t img[10001];
static uint8_t td[4002];

ZTEST(uds_isotp, test_download_into_slot2_through_isotp)
{
	uint32_t pending = 0U;
	const uint32_t size = sizeof(img);

	for (size_t i = 0; i < size; i++) {
		img[i] = (uint8_t)(i * 7U + (i >> 9));
	}
	tester_bind();

	zassert_equal(T(0x10, 0x03), 6);
	zassert_equal(T(0x10, 0x02), 6);
	zassert_equal(T(0x27, 0x01), 6);
	const uint32_t seed = ((uint32_t)t_rsp[2] << 24) | ((uint32_t)t_rsp[3] << 16) |
			      ((uint32_t)t_rsp[4] << 8) | t_rsp[5];
	const uint32_t key = uds_security_key(seed);

	zassert_equal(T(0x27, 0x02, (uint8_t)(key >> 24), (uint8_t)(key >> 16), (uint8_t)(key >> 8),
			(uint8_t)key), 2);
	zassert_equal(t_rsp[0], 0x67U);

	/* erase 3 x 4 KB: 0x78 first, then the positive response */
	const uint8_t erase[] = {0x31, 0x01, 0xFF, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00,
				 (uint8_t)(size >> 24), (uint8_t)(size >> 16), (uint8_t)(size >> 8),
				 (uint8_t)size};

	zassert_equal(transact(erase, sizeof(erase), &pending), 5);
	zassert_equal(t_rsp[0], 0x71U);
	zassert_true(pending >= 1U);

	const uint8_t rd[] = {0x34, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, (uint8_t)(size >> 24),
			      (uint8_t)(size >> 16), (uint8_t)(size >> 8), (uint8_t)size};

	zassert_equal(transact(rd, sizeof(rd), NULL), 4);
	zassert_equal(t_rsp[0], 0x74U);
	const size_t max_blk = (((size_t)t_rsp[2] << 8) | t_rsp[3]) - 2U;
	/* blocks smaller than the maximum and not a multiple of the 8-byte
	 * flash write block: exercises the flash backend's tail buffering */
	const size_t blk = 3333U;

	zassert_equal(max_blk, 4000U);

	uint8_t bsc = 1U;

	for (size_t off = 0; off < size; off += blk, bsc++) {
		const size_t n = MIN(blk, size - off);

		td[0] = 0x36;
		td[1] = bsc;
		memcpy(&td[2], &img[off], n);
		zassert_equal(transact(td, n + 2U, NULL), 2);
		zassert_equal(t_rsp[0], 0x76U);
		zassert_equal(t_rsp[1], bsc);
	}
	const uint32_t crc = uds_crc32(0U, img, size);
	const uint8_t rte[] = {0x37, (uint8_t)(crc >> 24), (uint8_t)(crc >> 16), (uint8_t)(crc >> 8),
			       (uint8_t)crc};

	zassert_equal(transact(rte, sizeof(rte), NULL), 5);
	zassert_equal(t_rsp[0], 0x77U);

	zassert_equal(T(0x22, 0xF1, 0xA0), 12);
	zassert_equal(t_rsp[3], UDS_SLOT_VALID);

	/* the stub saw the programming session */
	zassert_equal(uds_stub_last_session(), UDS_SESSION_PROGRAMMING);
	zassert_equal(T(0x10, 0x01), 6);
	isotp_unbind(&t_rctx);
}

ZTEST(uds_isotp, test_request_during_a_job_gets_busy_repeat_request)
{
	struct rec_frame r;

	tester_bind();
	zassert_equal(T(0x10, 0x03), 6);
	zassert_equal(T(0x10, 0x02), 6);
	zassert_equal(T(0x27, 0x01), 6);
	const uint32_t seed = ((uint32_t)t_rsp[2] << 24) | ((uint32_t)t_rsp[3] << 16) |
			      ((uint32_t)t_rsp[4] << 8) | t_rsp[5];
	const uint32_t key = uds_security_key(seed);

	zassert_equal(T(0x27, 0x02, (uint8_t)(key >> 24), (uint8_t)(key >> 16), (uint8_t)(key >> 8),
			(uint8_t)key), 2);
	isotp_unbind(&t_rctx);

	/* whole-slot erase: 105 blocks of 20 ms modelled erase time */
	k_msgq_purge(&rx_q);
	SEND(0x04, 0x31, 0x01, 0xFF, 0x00);
	EXPECT(&r, 0x03, 0x7F, 0x31, 0x78);
	k_msleep(100);
	SEND(0x02, 0x3E, 0x00);
	EXPECT(&r, 0x03, 0x7F, 0x3E, 0x21);
	do {
		zassert_true(get_frame(&r, 5000), "no final erase response");
	} while (r.f.data[1] == 0x7FU && r.f.data[3] == 0x78U);
	zassert_equal(r.f.data[0], 0x05U, "final erase response (SF, 5 bytes)");
	zassert_equal(r.f.data[1], 0x71U);
	zassert_equal(r.f.data[3], 0xFFU);

	tester_bind();
	zassert_equal(T(0x22, 0xF1, 0xA0), 12);
	zassert_equal(t_rsp[3], UDS_SLOT_ERASED);
	zassert_equal(T(0x10, 0x01), 6);
	isotp_unbind(&t_rctx);
}

ZTEST(uds_isotp, test_ecu_reset_and_s3_through_isotp)
{
	tester_bind();
	zassert_equal(T(0x10, 0x03), 6);
	zassert_equal(T(0x11, 0x01), 2);
	zassert_equal(t_rsp[0], 0x51U);
	k_msleep(50);
	zassert_equal(uds_stub_resets(), 1U);
	zassert_equal(T(0x22, 0xF1, 0x86), 4);
	zassert_equal(t_rsp[3], UDS_SESSION_DEFAULT, "server re-initialised after reset");

	/* S3: the extended session falls back to default after 5 s */
	zassert_equal(T(0x10, 0x03), 6);
	k_msleep(4000);
	zassert_equal(T(0x3E, 0x00), 2); /* keeps it alive */
	k_msleep(4000);
	zassert_equal(T(0x22, 0xF1, 0x86), 4);
	zassert_equal(t_rsp[3], UDS_SESSION_EXTENDED);
	k_msleep(5200);
	zassert_equal(T(0x22, 0xF1, 0x86), 4);
	zassert_equal(t_rsp[3], UDS_SESSION_DEFAULT);
	isotp_unbind(&t_rctx);
}

ZTEST(uds_isotp, test_ecu_reset_keeps_security_lockout)
{
	tester_bind();
	zassert_equal(T(0x10, 0x03), 6);
	for (int i = 0; i < 3; i++) {
		zassert_equal(T(0x27, 0x01), 6);
		zassert_equal(T(0x27, 0x02, 0x00, 0x00, 0x00, 0x00), 3);
	}
	zassert_equal(t_rsp[2], UDS_NRC_ENOA);
	const uint32_t resets = uds_stub_resets();

	zassert_equal(T(0x11, 0x01), 2);
	k_msleep(50);
	zassert_equal(uds_stub_resets(), resets + 1U);
	/* still locked out after the reset */
	zassert_equal(T(0x10, 0x03), 6);
	zassert_equal(T(0x27, 0x01), 3);
	zassert_equal(t_rsp[2], UDS_NRC_RTDNE);
	/* the 10 s delay runs out as usual */
	k_msleep(10100);
	zassert_equal(T(0x10, 0x03), 6);
	zassert_equal(T(0x27, 0x01), 6);
	zassert_equal(T(0x10, 0x01), 6);
	isotp_unbind(&t_rctx);
}
