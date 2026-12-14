/*
 * Unit tests of the UDS server core (lib/uds) with a fake clock, a fake
 * 64 KB flash slot and fake application hooks.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>
#include <zephyr/ztest.h>

#include "uds/uds_server.h"

#define SLOT_ADDR 0x00075000U
#define SLOT_SIZE (64U * 1024U)
#define BLOCK 4096U
#define ERASE_MS 20U
#define SEED 0xA1B2C3D4U

/* ---------------------------------------------------------------------- */
/* fakes                                                                  */
/* ---------------------------------------------------------------------- */

static struct uds_server srv;
static struct uds_cfg cfg;
static uint32_t now;
static uint8_t flash[SLOT_SIZE];
static uint8_t rsp[64];
static size_t rsp_len;

static bool fake_idle;
static bool fail_erase;
static bool fail_write;
static bool fail_write_done;
static bool corrupt_read;
static uint32_t fake_seed;
static uint32_t n_erase;
static uint32_t n_write;
static uint32_t n_write_done;
static int last_session;
static uint8_t selftest_bits;
static uint16_t cal_ma;

static int f_read_did(void *ctx, uint16_t did, uint8_t *buf, size_t max)
{
	ARG_UNUSED(ctx);
	switch (did) {
	case UDS_DID_SERIAL:
		if (max < 5U) {
			return -(int)UDS_NRC_RTL;
		}
		memcpy(buf, "SN123", 5);
		return 5;
	case UDS_DID_MOTOR_SPEED:
		buf[0] = 0x04;
		buf[1] = 0xB0; /* 120.0 rpm */
		return 2;
	case UDS_DID_CAL_I_MAX:
		buf[0] = (uint8_t)(cal_ma >> 8);
		buf[1] = (uint8_t)cal_ma;
		return 2;
	case 0x0BADU:
		return -(int)UDS_NRC_CNC; /* application refuses */
	default:
		return -(int)UDS_NRC_ROOR;
	}
}

static int f_write_did(void *ctx, uint16_t did, const uint8_t *data, size_t len)
{
	ARG_UNUSED(ctx);
	zassert_equal(did, UDS_DID_CAL_I_MAX);
	zassert_equal(len, 2U);
	const uint16_t v = (uint16_t)((data[0] << 8) | data[1]);

	if (v < 200U || v > 1500U) {
		return UDS_NRC_ROOR;
	}
	cal_ma = v;
	return 0;
}

static bool f_idle(void *ctx)
{
	ARG_UNUSED(ctx);
	return fake_idle;
}

static int f_self_test(void *ctx, uint8_t *res, size_t max)
{
	ARG_UNUSED(ctx);
	zassert_true(max >= 2U);
	res[0] = selftest_bits;
	res[1] = 0x5A;
	return 2;
}

static int f_erase_block(void *ctx, uint32_t block)
{
	ARG_UNUSED(ctx);
	if (fail_erase || block * BLOCK >= SLOT_SIZE) {
		return -5;
	}
	memset(&flash[block * BLOCK], 0xFF, BLOCK);
	now += ERASE_MS; /* the fake clock advances like a real page erase */
	n_erase++;
	return 0;
}

static int f_write(void *ctx, uint32_t off, const uint8_t *data, size_t len)
{
	ARG_UNUSED(ctx);
	if (fail_write || off + len > SLOT_SIZE) {
		return -5;
	}
	for (size_t i = 0; i < len; i++) {
		flash[off + i] &= data[i]; /* NOR flash: bits only go 1 -> 0 */
	}
	n_write++;
	return 0;
}

static int f_write_done(void *ctx)
{
	ARG_UNUSED(ctx);
	n_write_done++;
	return fail_write_done ? -5 : 0;
}

static int f_read(void *ctx, uint32_t off, uint8_t *data, size_t len)
{
	ARG_UNUSED(ctx);
	memcpy(data, &flash[off], len);
	if (corrupt_read && off == 0U) {
		data[0] ^= 0x01U;
	}
	return 0;
}

static uint32_t f_random32(void *ctx)
{
	ARG_UNUSED(ctx);
	return fake_seed;
}

static void f_session_changed(void *ctx, enum uds_session s)
{
	ARG_UNUSED(ctx);
	last_session = (int)s;
}

static const struct uds_ops ops = {
	.read_did = f_read_did,
	.write_did = f_write_did,
	.idle = f_idle,
	.self_test = f_self_test,
	.erase_block = f_erase_block,
	.write = f_write,
	.write_done = f_write_done,
	.read = f_read,
	.random32 = f_random32,
	.session_changed = f_session_changed,
};

static void setup_server(void)
{
	uds_default_cfg(&cfg);
	cfg.slot_addr = SLOT_ADDR;
	cfg.slot_size = SLOT_SIZE;
	cfg.erase_block = BLOCK;
	now = 1000U;
	fake_idle = true;
	fail_erase = fail_write = fail_write_done = corrupt_read = false;
	fake_seed = SEED;
	n_erase = n_write = n_write_done = 0U;
	last_session = 0;
	selftest_bits = 0U;
	cal_ma = 1500U;
	memset(flash, 0xA5, sizeof(flash));
	uds_server_init(&srv, &cfg, &ops, now);
}

static void before(void *f)
{
	ARG_UNUSED(f);
	setup_server();
}

ZTEST_SUITE(uds, NULL, NULL, before, NULL, NULL);

/* ---------------------------------------------------------------------- */
/* helpers                                                                */
/* ---------------------------------------------------------------------- */

static size_t do_req(const uint8_t *req, size_t len)
{
	memset(rsp, 0, sizeof(rsp));
	rsp_len = uds_server_process(&srv, req, len, rsp, sizeof(rsp), now);
	return rsp_len;
}

#define REQ(...) do_req((const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__}))

#define ASSERT_NRC(sid, code)                                                                  \
	do {                                                                                   \
		zassert_equal(rsp_len, 3U, "expected NRC 0x%02x, got len %u", code,           \
			      (unsigned int)rsp_len);                                          \
		zassert_equal(rsp[0], 0x7FU, "not a negative response");                       \
		zassert_equal(rsp[1], (sid));                                                  \
		zassert_equal(rsp[2], (code), "NRC 0x%02x != 0x%02x", rsp[2], (code));         \
	} while (0)

#define ASSERT_POS(sid) zassert_equal(rsp[0], UDS_POS(sid), "rsp 0x%02x", rsp[0])

static void put_be32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

static uint32_t be32(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void extended(void)
{
	REQ(0x10, 0x03);
	ASSERT_POS(UDS_SID_DSC);
}

static void unlock(void)
{
	REQ(0x27, 0x01);
	ASSERT_POS(UDS_SID_SA);
	const uint32_t key = uds_security_key(be32(&rsp[2]));
	uint8_t req[6] = {0x27, 0x02};

	put_be32(&req[2], key);
	do_req(req, sizeof(req));
	zassert_equal(rsp_len, 2U);
	ASSERT_POS(UDS_SID_SA);
}

static void programming_unlocked(void)
{
	extended();
	REQ(0x10, 0x02);
	ASSERT_POS(UDS_SID_DSC);
	unlock();
}

/* Run the current job to completion. Returns the number of 0x78 responses;
 * the final response is left in rsp / rsp_len.
 */
static uint32_t run_job(uint8_t sid)
{
	uint32_t pending = 0U;
	uint32_t guard = 0U;

	rsp_len = 0U;
	while (uds_server_busy(&srv)) {
		const size_t n = uds_server_continue(&srv, rsp, sizeof(rsp), now);

		zassert_true(++guard < 100000U, "job does not finish");
		if (n == 0U) {
			continue;
		}
		if (rsp[0] == 0x7FU && rsp[2] == UDS_NRC_RCRRP) {
			zassert_equal(rsp[1], sid);
			pending++;
			if (uds_server_busy(&srv)) {
				continue;
			}
		}
		rsp_len = n;
	}
	return pending;
}

static void erase(uint32_t size)
{
	uint8_t req[13] = {0x31, 0x01, 0xFF, 0x00, 0x44};

	put_be32(&req[5], SLOT_ADDR);
	put_be32(&req[9], size);
	zassert_equal(do_req(req, sizeof(req)), 0U);
	zassert_true(uds_server_busy(&srv));
	run_job(UDS_SID_RC);
	zassert_equal(rsp_len, 5U);
	ASSERT_POS(UDS_SID_RC);
}

static void request_download(uint32_t size)
{
	uint8_t req[11] = {0x34, 0x00, 0x44};

	put_be32(&req[3], SLOT_ADDR);
	put_be32(&req[7], size);
	do_req(req, sizeof(req));
}

static void transfer(uint8_t bsc, const uint8_t *data, size_t n)
{
	static uint8_t req[4096];

	req[0] = 0x36;
	req[1] = bsc;
	memcpy(&req[2], data, n);
	do_req(req, n + 2U);
}

static void transfer_exit(uint32_t crc)
{
	uint8_t req[5] = {0x37};

	put_be32(&req[1], crc);
	zassert_equal(do_req(req, sizeof(req)), 0U, "0x37 must start the verify job");
	run_job(UDS_SID_RTE);
}

static uint8_t image[24U * 1024U];

static void make_image(size_t n)
{
	for (size_t i = 0; i < n; i++) {
		image[i] = (uint8_t)((i * 31U) ^ (i >> 8));
	}
}

/* Full download of image[0..n) in blocks of blk bytes; returns last BSC. */
static uint8_t download(size_t n, size_t blk)
{
	uint8_t bsc = 0U;

	request_download((uint32_t)n);
	ASSERT_POS(UDS_SID_RD);
	for (size_t off = 0; off < n; off += blk) {
		bsc++;
		transfer(bsc, &image[off], MIN(blk, n - off));
		zassert_equal(rsp_len, 2U, "block at %u", (unsigned int)off);
		ASSERT_POS(UDS_SID_TD);
		zassert_equal(rsp[1], bsc);
	}
	return bsc;
}

/* ---------------------------------------------------------------------- */
/* general                                                                */
/* ---------------------------------------------------------------------- */

ZTEST(uds, test_crc32_check_value)
{
	zassert_equal(uds_crc32(0U, (const uint8_t *)"123456789", 9U), 0xCBF43926U);
	/* chaining gives the same result as one call */
	const uint32_t c = uds_crc32(uds_crc32(0U, (const uint8_t *)"1234", 4U),
				     (const uint8_t *)"56789", 5U);
	zassert_equal(c, 0xCBF43926U);
}

ZTEST(uds, test_security_key_vectors)
{
	/* fixed vectors shared with the tester (hil-test-framework) */
	zassert_equal(uds_security_key(0x11223344U), 0xA2D00C84U);
	zassert_equal(uds_security_key(SEED), 0xDA57D4DCU);
}

ZTEST(uds, test_unknown_service_and_empty_request)
{
	REQ(0x85, 0x01);
	ASSERT_NRC(0x85, UDS_NRC_SNS);
	zassert_equal(uds_server_process(&srv, rsp, 0U, rsp, sizeof(rsp), now), 0U);
	zassert_equal(srv.n_neg, 1U);
}

ZTEST(uds, test_nrc_names)
{
	zassert_str_equal(uds_nrc_name(0x78), "RCRRP");
	zassert_str_equal(uds_nrc_name(0x31), "ROOR");
	zassert_str_equal(uds_nrc_name(0x7F), "SNSIAS");
	zassert_str_equal(uds_nrc_name(0x99), "?");
	static const uint8_t all[] = {0x10, 0x11, 0x12, 0x13, 0x14, 0x21, 0x22, 0x24, 0x31,
				      0x33, 0x35, 0x36, 0x37, 0x70, 0x71, 0x72, 0x73, 0x78, 0x7F};

	for (size_t i = 0; i < ARRAY_SIZE(all); i++) {
		zassert_true(strcmp(uds_nrc_name(all[i]), "?") != 0, "0x%02x", all[i]);
	}
}

/* ---------------------------------------------------------------------- */
/* 0x10 sessions, 0x3E, S3                                                */
/* ---------------------------------------------------------------------- */

ZTEST(uds, test_session_transitions_and_timing_record)
{
	REQ(0x10, 0x03);
	zassert_equal(rsp_len, 6U);
	const uint8_t exp[] = {0x50, 0x03, 0x00, 0x32, 0x01, 0xF4}; /* P2 50 ms, P2* 5000 ms */

	zassert_mem_equal(rsp, exp, sizeof(exp));
	zassert_equal(last_session, UDS_SESSION_EXTENDED);
	REQ(0x10, 0x02);
	ASSERT_POS(UDS_SID_DSC);
	zassert_equal(srv.session, UDS_SESSION_PROGRAMMING);
	REQ(0x10, 0x01);
	ASSERT_POS(UDS_SID_DSC);
	zassert_equal(srv.session, UDS_SESSION_DEFAULT);
}

ZTEST(uds, test_session_rules)
{
	REQ(0x10, 0x02); /* programming only via extended */
	ASSERT_NRC(UDS_SID_DSC, UDS_NRC_CNC);
	extended();
	fake_idle = false; /* motor turning */
	REQ(0x10, 0x02);
	ASSERT_NRC(UDS_SID_DSC, UDS_NRC_CNC);
	fake_idle = true;
	REQ(0x10, 0x02);
	ASSERT_POS(UDS_SID_DSC);
	REQ(0x10, 0x03); /* no way back to extended */
	ASSERT_NRC(UDS_SID_DSC, UDS_NRC_CNC);
}

ZTEST(uds, test_session_format_errors)
{
	REQ(0x10);
	ASSERT_NRC(UDS_SID_DSC, UDS_NRC_IMLOIF);
	REQ(0x10, 0x04);
	ASSERT_NRC(UDS_SID_DSC, UDS_NRC_SFNS);
	REQ(0x10, 0x03, 0x00);
	ASSERT_NRC(UDS_SID_DSC, UDS_NRC_IMLOIF);
}

ZTEST(uds, test_session_suppress_positive_response)
{
	zassert_equal(REQ(0x10, 0x83), 0U);
	zassert_equal(srv.session, UDS_SESSION_EXTENDED);
}

ZTEST(uds, test_tester_present)
{
	REQ(0x3E, 0x00);
	zassert_equal(rsp_len, 2U);
	zassert_equal(rsp[0], 0x7EU);
	zassert_equal(REQ(0x3E, 0x80), 0U);
	REQ(0x3E, 0x01);
	ASSERT_NRC(UDS_SID_TP, UDS_NRC_SFNS);
	REQ(0x3E);
	ASSERT_NRC(UDS_SID_TP, UDS_NRC_IMLOIF);
	REQ(0x3E, 0x00, 0x00);
	ASSERT_NRC(UDS_SID_TP, UDS_NRC_IMLOIF);
}

ZTEST(uds, test_s3_timeout_and_tester_present)
{
	extended();
	unlock();
	now += 4000U;
	uds_server_tick(&srv, now);
	zassert_equal(srv.session, UDS_SESSION_EXTENDED);
	zassert_equal(REQ(0x3E, 0x80), 0U); /* keeps the session alive */
	now += 4999U;
	uds_server_tick(&srv, now);
	zassert_equal(srv.session, UDS_SESSION_EXTENDED);
	now += 1U;
	uds_server_tick(&srv, now);
	zassert_equal(srv.session, UDS_SESSION_DEFAULT);
	zassert_false(srv.unlocked);
	zassert_equal(last_session, UDS_SESSION_DEFAULT);
	zassert_equal(srv.n_s3_timeouts, 1U);
}

ZTEST(uds, test_no_s3_in_default_session)
{
	now += 60000U;
	last_session = -1;
	uds_server_tick(&srv, now);
	zassert_equal(srv.session, UDS_SESSION_DEFAULT);
	zassert_equal(last_session, -1); /* no transition reported */
}

/* ---------------------------------------------------------------------- */
/* 0x22                                                                   */
/* ---------------------------------------------------------------------- */

ZTEST(uds, test_rdbi_single_and_multiple)
{
	REQ(0x22, 0x01, 0x00);
	const uint8_t a[] = {0x62, 0x01, 0x00, 0x04, 0xB0};

	zassert_equal(rsp_len, sizeof(a));
	zassert_mem_equal(rsp, a, sizeof(a));

	REQ(0x22, 0xF1, 0x86, 0xF1, 0x8C);
	const uint8_t b[] = {0x62, 0xF1, 0x86, 0x01, 0xF1, 0x8C, 'S', 'N', '1', '2', '3'};

	zassert_equal(rsp_len, sizeof(b));
	zassert_mem_equal(rsp, b, sizeof(b));
}

ZTEST(uds, test_rdbi_skips_unknown_dids)
{
	REQ(0x22, 0x12, 0x34, 0x01, 0x00);
	zassert_equal(rsp_len, 5U);
	REQ(0x22, 0x12, 0x34);
	ASSERT_NRC(UDS_SID_RDBI, UDS_NRC_ROOR);
}

ZTEST(uds, test_rdbi_format_errors)
{
	REQ(0x22);
	ASSERT_NRC(UDS_SID_RDBI, UDS_NRC_IMLOIF);
	REQ(0x22, 0x01);
	ASSERT_NRC(UDS_SID_RDBI, UDS_NRC_IMLOIF);
	REQ(0x22, 0x01, 0x00, 0x01);
	ASSERT_NRC(UDS_SID_RDBI, UDS_NRC_IMLOIF);
	/* nine DIDs: more than UDS_RDBI_MAX_DIDS */
	REQ(0x22, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0);
	ASSERT_NRC(UDS_SID_RDBI, UDS_NRC_IMLOIF);
}

ZTEST(uds, test_rdbi_response_too_long_and_app_nrc)
{
	uint8_t small[10];
	const uint8_t req[] = {0x22, 0xF1, 0xA0, 0xF1, 0xA0};

	zassert_equal(uds_server_process(&srv, req, sizeof(req), small, sizeof(small), now), 3U);
	zassert_equal(small[2], UDS_NRC_RTL);

	REQ(0x22, 0x0B, 0xAD);
	ASSERT_NRC(UDS_SID_RDBI, UDS_NRC_CNC);
}

ZTEST(uds, test_rdbi_slot_status_did)
{
	REQ(0x22, 0xF1, 0xA0);
	zassert_equal(rsp_len, 3U + 9U);
	zassert_equal(rsp[3], UDS_SLOT_UNKNOWN);
}

/* ---------------------------------------------------------------------- */
/* 0x27 and 0x2E                                                          */
/* ---------------------------------------------------------------------- */

ZTEST(uds, test_security_not_in_default_session)
{
	REQ(0x27, 0x01);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_SNSIAS);
}

ZTEST(uds, test_security_seed_key)
{
	extended();
	REQ(0x27, 0x01);
	zassert_equal(rsp_len, 6U);
	zassert_equal(be32(&rsp[2]), SEED);
	REQ(0x27, 0x02, 0xDA, 0x57, 0xD4, 0xDC);
	zassert_equal(rsp_len, 2U);
	ASSERT_POS(UDS_SID_SA);
	zassert_true(srv.unlocked);
	/* already unlocked: zero seed */
	REQ(0x27, 0x01);
	zassert_equal(be32(&rsp[2]), 0U);
	/* a session change relocks */
	REQ(0x10, 0x03);
	zassert_false(srv.unlocked);
}

ZTEST(uds, test_security_zero_seed_avoided)
{
	extended();
	fake_seed = 0U;
	REQ(0x27, 0x01);
	zassert_equal(be32(&rsp[2]), 1U);
}

ZTEST(uds, test_security_key_without_seed)
{
	extended();
	REQ(0x27, 0x02, 0, 0, 0, 0);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_RSE);
}

ZTEST(uds, test_security_format_errors)
{
	extended();
	REQ(0x27);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_IMLOIF);
	REQ(0x27, 0x03);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_SFNS);
	REQ(0x27, 0x01, 0x00);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_IMLOIF);
	REQ(0x27, 0x01);
	REQ(0x27, 0x02, 0xDA, 0x57, 0xD4);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_IMLOIF);
}

ZTEST(uds, test_security_invalid_key_lockout_and_delay)
{
	extended();
	for (int i = 0; i < 2; i++) {
		REQ(0x27, 0x01);
		REQ(0x27, 0x02, 0x00, 0x00, 0x00, 0x00);
		ASSERT_NRC(UDS_SID_SA, UDS_NRC_IK);
	}
	REQ(0x27, 0x01);
	REQ(0x27, 0x02, 0x00, 0x00, 0x00, 0x00);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_ENOA);
	/* seed refused until the delay expired, even with the right key path */
	REQ(0x27, 0x01);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_RTDNE);
	now += 9999U;
	REQ(0x27, 0x01);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_RTDNE);
	now += 1U;
	uds_server_tick(&srv, now);
	REQ(0x27, 0x01);
	ASSERT_POS(UDS_SID_SA);
	REQ(0x27, 0x02, 0xDA, 0x57, 0xD4, 0xDC);
	ASSERT_POS(UDS_SID_SA);
}

ZTEST(uds, test_security_seed_single_use)
{
	extended();
	REQ(0x27, 0x01);
	REQ(0x27, 0x02, 0x00, 0x00, 0x00, 0x00);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_IK);
	REQ(0x27, 0x02, 0xDA, 0x57, 0xD4, 0xDC); /* right key, but the seed is used up */
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_RSE);
}

ZTEST(uds, test_security_suppress_positive)
{
	extended();
	zassert_equal(REQ(0x27, 0x81), 0U);
	zassert_equal(REQ(0x27, 0x82, 0xDA, 0x57, 0xD4, 0xDC), 0U);
	zassert_true(srv.unlocked);
}

ZTEST(uds, test_wdbi_session_and_security)
{
	REQ(0x2E, 0x02, 0x00, 0x03, 0xE8);
	ASSERT_NRC(UDS_SID_WDBI, UDS_NRC_SNSIAS);
	extended();
	REQ(0x2E, 0x02, 0x00, 0x03, 0xE8);
	ASSERT_NRC(UDS_SID_WDBI, UDS_NRC_SAD);
	unlock();
	REQ(0x2E, 0x02, 0x00, 0x03, 0xE8);
	zassert_equal(rsp_len, 3U);
	const uint8_t exp[] = {0x6E, 0x02, 0x00};

	zassert_mem_equal(rsp, exp, sizeof(exp));
	zassert_equal(cal_ma, 1000U);
	REQ(0x22, 0x02, 0x00);
	zassert_equal(rsp[3], 0x03);
	zassert_equal(rsp[4], 0xE8);
}

ZTEST(uds, test_wdbi_errors)
{
	extended();
	unlock();
	REQ(0x2E, 0x02, 0x00, 0x00, 0x64); /* 100 mA: below the range */
	ASSERT_NRC(UDS_SID_WDBI, UDS_NRC_ROOR);
	REQ(0x2E, 0xF1, 0x8C, 0x41, 0x42); /* read-only DID */
	ASSERT_NRC(UDS_SID_WDBI, UDS_NRC_ROOR);
	REQ(0x2E, 0x12, 0x34, 0x00, 0x01); /* unknown DID */
	ASSERT_NRC(UDS_SID_WDBI, UDS_NRC_ROOR);
	REQ(0x2E, 0x02, 0x00, 0x03);
	ASSERT_NRC(UDS_SID_WDBI, UDS_NRC_IMLOIF);
	REQ(0x2E, 0x02, 0x00);
	ASSERT_NRC(UDS_SID_WDBI, UDS_NRC_IMLOIF);
	fake_idle = false;
	REQ(0x2E, 0x02, 0x00, 0x03, 0xE8);
	ASSERT_NRC(UDS_SID_WDBI, UDS_NRC_CNC);
	zassert_equal(cal_ma, 1500U);
}

/* ---------------------------------------------------------------------- */
/* 0x31                                                                   */
/* ---------------------------------------------------------------------- */

ZTEST(uds, test_routine_control_format_errors)
{
	REQ(0x31, 0x01, 0x02, 0x01);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_SNSIAS);
	extended();
	REQ(0x31, 0x01, 0x02);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_IMLOIF);
	REQ(0x31, 0x04, 0x02, 0x01);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_SFNS);
	REQ(0x31, 0x01, 0x12, 0x34);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_ROOR);
	REQ(0x31, 0x01, 0x02, 0x01, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_IMLOIF);
}

ZTEST(uds, test_self_test)
{
	extended();
	REQ(0x31, 0x03, 0x02, 0x01);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_RSE); /* results before start */
	REQ(0x31, 0x01, 0x02, 0x01);
	const uint8_t start[] = {0x71, 0x01, 0x02, 0x01, 0x00, 0x5A};

	zassert_equal(rsp_len, sizeof(start));
	zassert_mem_equal(rsp, start, sizeof(start));
	REQ(0x31, 0x03, 0x02, 0x01);
	zassert_equal(rsp[1], 0x03);
	zassert_equal(rsp[4], 0x00);
	REQ(0x31, 0x02, 0x02, 0x01);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_SFNS); /* no stop for this routine */
	selftest_bits = 0x05U;
	REQ(0x31, 0x01, 0x02, 0x01);
	zassert_equal(rsp[4], 0x05);
	fake_idle = false;
	REQ(0x31, 0x01, 0x02, 0x01);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_CNC);
	zassert_equal(REQ(0x31, 0x83, 0x02, 0x01), 0U); /* suppressed results */
}

ZTEST(uds, test_self_test_only_in_extended)
{
	programming_unlocked();
	REQ(0x31, 0x01, 0x02, 0x01);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_ROOR);
}

ZTEST(uds, test_erase_preconditions)
{
	extended();
	REQ(0x31, 0x01, 0xFF, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_ROOR); /* not in extended */
	REQ(0x10, 0x02);
	REQ(0x31, 0x01, 0xFF, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_SAD);
	unlock();
	REQ(0x31, 0x02, 0xFF, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_SFNS);
	REQ(0x31, 0x01, 0xFF, 0x00, 0x44, 0, 0x07, 0x50);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_IMLOIF);
	REQ(0x31, 0x01, 0xFF, 0x00, 0x24, 0x00, 0x07, 0x50, 0x00, 0x00, 0x10, 0x00, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_ROOR); /* ALFID */
	REQ(0x31, 0x01, 0xFF, 0x00, 0x44, 0x00, 0x07, 0x60, 0x00, 0x00, 0x00, 0x10, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_ROOR); /* address */
	REQ(0x31, 0x01, 0xFF, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x01, 0x00, 0x01);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_ROOR); /* size > slot */
	REQ(0x31, 0x01, 0xFF, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_ROOR); /* size 0 */
	fake_idle = false;
	REQ(0x31, 0x01, 0xFF, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_CNC);
	zassert_false(uds_server_busy(&srv));
}

ZTEST(uds, test_erase_whole_slot_with_response_pending)
{
	programming_unlocked();
	zassert_equal(REQ(0x31, 0x01, 0xFF, 0x00), 0U);
	zassert_true(uds_server_busy(&srv));

	/* first continue: 0x78 before any work */
	rsp_len = uds_server_continue(&srv, rsp, sizeof(rsp), now);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_RCRRP);
	zassert_equal(n_erase, 0U);

	/* a request while busy is refused with busyRepeatRequest */
	REQ(0x3E, 0x00);
	ASSERT_NRC(UDS_SID_TP, 0x21);

	const uint32_t pending = run_job(UDS_SID_RC);

	zassert_equal(pending, 0U); /* 16 blocks x 20 ms < P2* / 2 */
	const uint8_t exp[] = {0x71, 0x01, 0xFF, 0x00, 0x00};

	zassert_equal(rsp_len, sizeof(exp));
	zassert_mem_equal(rsp, exp, sizeof(exp));
	zassert_equal(n_erase, SLOT_SIZE / BLOCK);
	for (size_t i = 0; i < SLOT_SIZE; i++) {
		zassert_equal(flash[i], 0xFF);
	}
	REQ(0x22, 0xF1, 0xA0);
	zassert_equal(rsp[3], UDS_SLOT_ERASED);
	zassert_equal(srv.n_rcrrp, 1U);
}

ZTEST(uds, test_response_pending_repeats_every_half_p2star)
{
	cfg.p2_star_ms = 100U; /* 0x78 every 50 ms */
	uds_server_init(&srv, &cfg, &ops, now);
	programming_unlocked();
	REQ(0x31, 0x01, 0xFF, 0x00);
	/* 16 x 20 ms = 320 ms: 0x78 at 0, then at 60, 120, 180, 240, 300 ms */
	zassert_equal(run_job(UDS_SID_RC), 6U);
	ASSERT_POS(UDS_SID_RC);
}

ZTEST(uds, test_response_pending_after_first_delay)
{
	cfg.rcrrp_first_ms = 40U;
	uds_server_init(&srv, &cfg, &ops, now);
	programming_unlocked();
	/* 2 blocks: 0 ms no 0x78, first step, 20 ms no 0x78, second step: done */
	REQ(0x31, 0x01, 0xFF, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x00, 0x20, 0x00);
	zassert_equal(uds_server_continue(&srv, rsp, sizeof(rsp), now), 0U);
	zassert_equal(run_job(UDS_SID_RC), 0U);
	ASSERT_POS(UDS_SID_RC);
	REQ(0x31, 0x01, 0xFF, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x00, 0x40, 0x00);
	zassert_equal(rsp_len, 0U);
	zassert_equal(run_job(UDS_SID_RC), 1U); /* 4 blocks: 0x78 at 40 ms */
}

ZTEST(uds, test_suppressed_erase_response_rules)
{
	cfg.rcrrp_first_ms = 1000U;
	uds_server_init(&srv, &cfg, &ops, now);
	programming_unlocked();
	/* short erase, no 0x78: the positive response stays suppressed */
	REQ(0x31, 0x81, 0xFF, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x00, 0x10, 0x00);
	zassert_equal(run_job(UDS_SID_RC), 0U);
	zassert_equal(rsp_len, 0U);
	/* after a 0x78 the final response is sent even with the SPRMIB set */
	cfg.rcrrp_first_ms = 0U;
	srv.cfg.rcrrp_first_ms = 0U;
	REQ(0x31, 0x81, 0xFF, 0x00);
	zassert_equal(run_job(UDS_SID_RC), 1U);
	zassert_equal(rsp_len, 5U);
	ASSERT_POS(UDS_SID_RC);
}

ZTEST(uds, test_erase_failure)
{
	programming_unlocked();
	fail_erase = true;
	REQ(0x31, 0x01, 0xFF, 0x00);
	run_job(UDS_SID_RC);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_GPF);
	REQ(0x22, 0xF1, 0xA0);
	zassert_equal(rsp[3], UDS_SLOT_INVALID);
}

/* ---------------------------------------------------------------------- */
/* 0x34 / 0x36 / 0x37                                                     */
/* ---------------------------------------------------------------------- */

ZTEST(uds, test_download_preconditions)
{
	request_download(4096U);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_SNSIAS);
	extended();
	request_download(4096U);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_SNSIAS);
	REQ(0x10, 0x02);
	request_download(4096U);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_SAD);
	unlock();
	request_download(4096U);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_UDNA); /* not erased */
	REQ(0x34, 0x00);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_IMLOIF);
	REQ(0x34, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x00, 0x10);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_IMLOIF);
	REQ(0x34, 0x00, 0x40, 0x00);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_ROOR); /* address length 0 */
	REQ(0x34, 0x00, 0x54, 0x00, 0x07, 0x50, 0x00, 0, 0, 0, 0x10, 0);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_ROOR); /* size length 5 */
	REQ(0x34, 0x11, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x00, 0x10, 0x00);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_ROOR); /* compression */
	REQ(0x34, 0x00, 0x44, 0x00, 0x07, 0x50, 0x10, 0x00, 0x00, 0x10, 0x00);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_ROOR); /* not the slot start */
	REQ(0x34, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x01, 0x00, 0x01);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_ROOR); /* larger than the slot */
	REQ(0x34, 0x00, 0x44, 0x00, 0x07, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_ROOR); /* empty */
	erase(4096U);
	request_download(8192U);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_UDNA); /* only 4 KB erased */
	fake_idle = false;
	request_download(4096U);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_CNC);
	fake_idle = true;
	request_download(4096U);
	const uint8_t exp[] = {0x74, 0x20, 0x0F, 0xA2}; /* 4002-byte blocks */

	zassert_equal(rsp_len, sizeof(exp));
	zassert_mem_equal(rsp, exp, sizeof(exp));
	request_download(4096U);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_CNC); /* already active */
	REQ(0x31, 0x01, 0xFF, 0x00);
	ASSERT_NRC(UDS_SID_RC, UDS_NRC_CNC); /* no erase during a download */
}

ZTEST(uds, test_download_and_verify)
{
	const size_t n = sizeof(image);

	make_image(n);
	programming_unlocked();
	erase((uint32_t)n);
	download(n, 4000U);
	REQ(0x22, 0xF1, 0xA0);
	zassert_equal(rsp[3], UDS_SLOT_DOWNLOADING);
	zassert_equal(be32(&rsp[4]), n);
	const uint32_t crc = uds_crc32(0U, image, n);

	transfer_exit(crc);
	zassert_equal(rsp_len, 5U);
	ASSERT_POS(UDS_SID_RTE);
	zassert_equal(be32(&rsp[1]), crc);
	zassert_mem_equal(flash, image, n);
	zassert_equal(n_write_done, 1U);
	REQ(0x22, 0xF1, 0xA0);
	zassert_equal(rsp[3], UDS_SLOT_VALID);
	zassert_equal(be32(&rsp[4]), n);
	zassert_equal(be32(&rsp[8]), crc);
	/* the slot is no longer blank: a new download needs a new erase */
	request_download((uint32_t)n);
	ASSERT_NRC(UDS_SID_RD, UDS_NRC_UDNA);
}

ZTEST(uds, test_download_crc_mismatch)
{
	const size_t n = 8192U;

	make_image(n);
	programming_unlocked();
	erase((uint32_t)n);
	download(n, 4000U);
	transfer_exit(uds_crc32(0U, image, n) ^ 0x1U);
	ASSERT_NRC(UDS_SID_RTE, UDS_NRC_GPF);
	REQ(0x22, 0xF1, 0xA0);
	zassert_equal(rsp[3], UDS_SLOT_INVALID);
}

ZTEST(uds, test_download_readback_corruption_detected)
{
	const size_t n = 8192U;

	make_image(n);
	programming_unlocked();
	erase((uint32_t)n);
	download(n, 4000U);
	corrupt_read = true; /* a flipped bit in flash */
	transfer_exit(uds_crc32(0U, image, n));
	ASSERT_NRC(UDS_SID_RTE, UDS_NRC_GPF);
}

ZTEST(uds, test_transfer_data_errors)
{
	make_image(8192U);
	programming_unlocked();
	transfer(1, image, 16);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_RSE); /* no download active */
	erase(8192U);
	request_download(8000U);
	transfer(2, image, 16);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_WBSC);
	REQ(0x36);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_IMLOIF);
	REQ(0x36, 0x01);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_IMLOIF); /* no data */
	transfer(1, image, 4001U);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_IMLOIF); /* above maxNumberOfBlockLength */
	transfer(1, image, 4000U);
	ASSERT_POS(UDS_SID_TD);
	const uint32_t writes = n_write;

	transfer(1, &image[4000], 4000U); /* repeated counter: acknowledged, not written */
	ASSERT_POS(UDS_SID_TD);
	zassert_equal(n_write, writes);
	transfer(2, &image[4000], 3000U);
	ASSERT_POS(UDS_SID_TD);
	transfer(3, &image[7000], 1001U);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_TDS); /* more than announced */
	REQ(0x37, 0, 0, 0, 0);
	ASSERT_NRC(UDS_SID_RTE, UDS_NRC_RSE); /* 1000 bytes still missing */
	REQ(0x37);
	ASSERT_NRC(UDS_SID_RTE, UDS_NRC_IMLOIF);
	fail_write = true;
	transfer(3, &image[7000], 1000U);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_GPF);
	transfer(3, &image[7000], 1000U);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_RSE); /* the download was aborted */
	REQ(0x22, 0xF1, 0xA0);
	zassert_equal(rsp[3], UDS_SLOT_INVALID);
}

ZTEST(uds, test_block_sequence_counter_wraps)
{
	cfg.max_block_len = 2U + 32U;
	uds_server_init(&srv, &cfg, &ops, now);
	const size_t n = 300U * 32U; /* 300 blocks: the counter wraps 0xFF -> 0x00 */

	make_image(n);
	programming_unlocked();
	erase((uint32_t)n);
	request_download((uint32_t)n);
	zassert_equal(rsp[3], 34U);
	uint8_t bsc = 1U;

	for (size_t off = 0; off < n; off += 32U, bsc++) {
		transfer(bsc, &image[off], 32U);
		zassert_equal(rsp_len, 2U, "bsc %u", bsc);
	}
	transfer_exit(uds_crc32(0U, image, n));
	ASSERT_POS(UDS_SID_RTE);
}

ZTEST(uds, test_transfer_exit_errors)
{
	programming_unlocked();
	REQ(0x37, 0, 0, 0, 0);
	ASSERT_NRC(UDS_SID_RTE, UDS_NRC_RSE);
	make_image(4096U);
	erase(4096U);
	download(4096U, 4000U);
	fail_write_done = true;
	REQ(0x37, 0, 0, 0, 0);
	ASSERT_NRC(UDS_SID_RTE, UDS_NRC_GPF);
	REQ(0x36, 0x01, 0x00);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_RSE);
}

ZTEST(uds, test_session_change_aborts_download)
{
	make_image(4096U);
	programming_unlocked();
	erase(4096U);
	request_download(4096U);
	transfer(1, image, 1000U);
	REQ(0x10, 0x01);
	REQ(0x22, 0xF1, 0xA0);
	zassert_equal(rsp[3], UDS_SLOT_INVALID);
	transfer(2, image, 1000U);
	ASSERT_NRC(UDS_SID_TD, UDS_NRC_SNSIAS);
	REQ(0x37, 0, 0, 0, 0);
	ASSERT_NRC(UDS_SID_RTE, UDS_NRC_SNSIAS);
}

ZTEST(uds, test_s3_timeout_aborts_download)
{
	make_image(4096U);
	programming_unlocked();
	erase(4096U);
	request_download(4096U);
	now += 5000U;
	uds_server_tick(&srv, now);
	zassert_equal(srv.session, UDS_SESSION_DEFAULT);
	zassert_false(srv.dl_active);
	zassert_equal(srv.slot_state, UDS_SLOT_INVALID);
}

ZTEST(uds, test_no_s3_timeout_while_job_runs)
{
	programming_unlocked();
	REQ(0x31, 0x01, 0xFF, 0x00);
	now += 6000U;
	uds_server_tick(&srv, now);
	zassert_equal(srv.session, UDS_SESSION_PROGRAMMING);
	run_job(UDS_SID_RC);
	ASSERT_POS(UDS_SID_RC);
}

/* ---------------------------------------------------------------------- */
/* 0x11                                                                   */
/* ---------------------------------------------------------------------- */

ZTEST(uds, test_ecu_reset)
{
	REQ(0x11, 0x01);
	const uint8_t exp[] = {0x51, 0x01};

	zassert_mem_equal(rsp, exp, sizeof(exp));
	zassert_equal(uds_server_take_reset(&srv), UDS_RESET_HARD);
	zassert_equal(uds_server_take_reset(&srv), UDS_RESET_NONE);
	zassert_equal(REQ(0x11, 0x83), 0U);
	zassert_equal(uds_server_take_reset(&srv), UDS_RESET_SOFT);
	REQ(0x11, 0x02);
	ASSERT_NRC(UDS_SID_ER, UDS_NRC_SFNS);
	REQ(0x11);
	ASSERT_NRC(UDS_SID_ER, UDS_NRC_IMLOIF);
	REQ(0x11, 0x01, 0x00);
	ASSERT_NRC(UDS_SID_ER, UDS_NRC_IMLOIF);
	zassert_equal(uds_server_take_reset(&srv), UDS_RESET_NONE);
}

ZTEST(uds, test_security_lockout_survives_reset)
{
	extended();
	for (int i = 0; i < 3; i++) {
		REQ(0x27, 0x01);
		REQ(0x27, 0x02, 0x00, 0x00, 0x00, 0x00);
	}
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_ENOA);
	REQ(0x11, 0x01);
	ASSERT_POS(UDS_SID_ER);
	zassert_equal(uds_server_take_reset(&srv), UDS_RESET_HARD);
	now += 100U;
	uds_server_reset(&srv, now);
	zassert_equal(srv.session, UDS_SESSION_DEFAULT);
	/* the reset does not end the 10 s delay */
	extended();
	REQ(0x27, 0x01);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_RTDNE);
	now += 9900U;
	uds_server_tick(&srv, now);
	extended(); /* S3 ran out meanwhile */
	REQ(0x27, 0x01);
	ASSERT_POS(UDS_SID_SA);
}

ZTEST(uds, test_security_failed_keys_survive_reset)
{
	extended();
	for (int i = 0; i < 2; i++) {
		REQ(0x27, 0x01);
		REQ(0x27, 0x02, 0x00, 0x00, 0x00, 0x00);
		ASSERT_NRC(UDS_SID_SA, UDS_NRC_IK);
	}
	uds_server_reset(&srv, now);
	zassert_false(srv.unlocked);
	extended();
	REQ(0x27, 0x01);
	REQ(0x27, 0x02, 0x00, 0x00, 0x00, 0x00);
	ASSERT_NRC(UDS_SID_SA, UDS_NRC_ENOA); /* third wrong key in total */
}

ZTEST(uds, test_counters)
{
	REQ(0x3E, 0x00);
	REQ(0x3E, 0x05);
	REQ(0x99);
	zassert_equal(srv.n_req, 3U);
	zassert_equal(srv.n_pos, 1U);
	zassert_equal(srv.n_neg, 2U);
}
