/*
 * J1939 transport sender (BAM and RTS/CTS) with a fake bus and clock.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>
#include <zephyr/ztest.h>

#include "j1939/j1939.h"

#define SA 0x80U
#define DA 0xF9U
#define PGN J1939_PGN_SOFT
#define MAXF 64

struct sent {
	uint32_t id;
	uint8_t d[8];
};

static struct sent frames[MAXF];
static size_t nf;
static bool fail_send;
static struct j1939_tp_tx tx;
static uint8_t msg[J1939_TP_TX_BUF];

static int fake_send(void *ctx, uint32_t can_id, const uint8_t data[8])
{
	ARG_UNUSED(ctx);
	if (fail_send) {
		return -1;
	}
	zassert_true(nf < MAXF);
	frames[nf].id = can_id;
	memcpy(frames[nf].d, data, 8);
	nf++;
	return 0;
}

static void reset(void *f)
{
	ARG_UNUSED(f);
	nf = 0U;
	fail_send = false;
	for (size_t i = 0; i < sizeof(msg); i++) {
		msg[i] = (uint8_t)(i * 7U + 3U);
	}
	j1939_tp_tx_init(&tx, fake_send, NULL, 50U);
}

static uint32_t pgn_of(uint32_t id)
{
	struct j1939_id j;

	j1939_id_decode(id, &j);
	return j.pgn;
}

static uint8_t da_of(uint32_t id)
{
	struct j1939_id j;

	j1939_id_decode(id, &j);
	return j.da;
}

static void cm(uint8_t ctrl, uint8_t b1, uint8_t b2, uint32_t now)
{
	const uint8_t d[8] = {ctrl, b1, b2, 0xFF, 0xFF, (uint8_t)(PGN & 0xFFU),
			      (uint8_t)((PGN >> 8) & 0xFFU), (uint8_t)(PGN >> 16)};

	j1939_tp_tx_on_cm(&tx, DA, d, now);
}

/* Reassemble the data packets that were sent and compare with msg. */
static void check_payload(size_t len)
{
	uint8_t got[J1939_TP_TX_BUF];
	bool have[40] = {false};

	memset(got, 0, sizeof(got));
	for (size_t i = 0; i < nf; i++) {
		if (pgn_of(frames[i].id) == J1939_PGN_TP_DT) {
			const uint8_t seq = frames[i].d[0];

			zassert_true(seq >= 1U && seq < 40U);
			memcpy(&got[(seq - 1U) * 7U], &frames[i].d[1], 7);
			have[seq] = true;
		}
	}
	for (size_t s = 1; s <= (len + 6U) / 7U; s++) {
		zassert_true(have[s], "packet %u missing", (unsigned)s);
	}
	zassert_mem_equal(got, msg, len);
}

ZTEST(j1939_tp, test_size_and_busy)
{
	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 8U, 0U), -2, "fits one frame");
	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, DA, msg, J1939_TP_TX_BUF + 1U, 0U), -2);
	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 9U, 0U), 0);
	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 9U, 0U), -1, "one session");
	reset(NULL);
	fail_send = true;
	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 9U, 0U), -3);
	zassert_false(j1939_tp_tx_busy(&tx));
}

ZTEST(j1939_tp, test_bam_timing_and_payload)
{
	const size_t len = 33U; /* 5 packets */
	uint32_t t;

	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, J1939_ADDR_GLOBAL, msg, len, 1000U), 0);
	zassert_equal(nf, 1U);
	zassert_equal(pgn_of(frames[0].id), J1939_PGN_TP_CM);
	zassert_equal(da_of(frames[0].id), J1939_ADDR_GLOBAL);
	zassert_mem_equal(frames[0].d, ((uint8_t[]){32, 33, 0, 5, 0xFF, 0xDA, 0xFE, 0x00}), 8);
	zassert_equal(j1939_tp_tx_next_ms(&tx, 1000U), 50U);

	/* nothing before the 50 ms packet spacing */
	zassert_equal(j1939_tp_tx_poll(&tx, 1049U), J1939_TP_NONE);
	zassert_equal(nf, 1U);
	for (t = 1050U; nf < 6U; t += 50U) {
		const enum j1939_tp_result r = j1939_tp_tx_poll(&tx, t);

		zassert_equal(nf, 1U + (t - 1000U) / 50U, "one packet per 50 ms");
		zassert_equal(r, nf == 6U ? J1939_TP_DONE : J1939_TP_NONE);
		zassert_equal(j1939_tp_tx_poll(&tx, t + 10U), J1939_TP_NONE);
	}
	zassert_false(j1939_tp_tx_busy(&tx));
	zassert_equal(frames[5].d[6], 0xFFU, "last packet padded");
	check_payload(len);
	zassert_equal(tx.stats.completed, 1U);
	zassert_equal(tx.stats.packets, 5U);
}

static uint32_t fake_now;

static uint32_t fake_clock(void)
{
	return fake_now;
}

static int slow_send(void *ctx, uint32_t can_id, const uint8_t data[8])
{
	const int ret = fake_send(ctx, can_id, data);

	if (nf == 2U) {
		fake_now += 3U; /* the first data packet waits 3 ms for the controller */
	}
	return ret;
}

ZTEST(j1939_tp, test_bam_gap_from_end_of_slow_send)
{
	uint32_t sent_at[6]; /* when each send returned */

	j1939_tp_tx_init(&tx, slow_send, NULL, 50U);
	j1939_tp_tx_set_clock(&tx, fake_clock);
	fake_now = 1000U;
	sent_at[0] = fake_now;
	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, J1939_ADDR_GLOBAL, msg, 33U, fake_now), 0);
	while (j1939_tp_tx_busy(&tx)) {
		const size_t before = nf;

		fake_now++;
		(void)j1939_tp_tx_poll(&tx, fake_now);
		if (nf > before) {
			sent_at[nf - 1U] = fake_now;
		}
	}
	zassert_equal(nf, 6U);
	/* packet 1 left at 1053 (3 ms in the controller); packet 2 is timed from
	 * then (1103), not from the poll that sent packet 1 (1100 = 47 ms gap)
	 */
	zassert_equal(sent_at[1], 1053U);
	zassert_equal(sent_at[2], 1103U);
	for (size_t i = 1; i < 6U; i++) {
		zassert_true(sent_at[i] - sent_at[i - 1U] >= 50U, "gap %u", (unsigned)i);
	}
	check_payload(33U);
}

/* Sub-millisecond time base: the bus time is in microseconds, the sender
 * sees the truncated millisecond (as k_uptime_get_32()) and a clock that is
 * either truncated or rounded up. Each send takes 0.37 ms.
 */
static uint64_t us_now;
static uint64_t us_sent[MAXF];

static int us_send(void *ctx, uint32_t can_id, const uint8_t data[8])
{
	const int ret = fake_send(ctx, can_id, data);

	us_sent[nf - 1U] = us_now;
	us_now += 370U;
	return ret;
}

static uint32_t us_clock_floor(void)
{
	return (uint32_t)(us_now / 1000U);
}

static uint32_t us_clock_ceil(void)
{
	return (uint32_t)((us_now + 999U) / 1000U);
}

/* BAM of 5 packets with polls every 0.1 ms; returns the smallest gap in us. */
static uint64_t bam_min_gap_us(uint32_t (*clk)(void))
{
	uint64_t min_gap = UINT64_MAX;

	nf = 0U;
	j1939_tp_tx_init(&tx, us_send, NULL, 50U);
	j1939_tp_tx_set_clock(&tx, clk);
	us_now = 1000600U; /* 1000.6 ms */
	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, J1939_ADDR_GLOBAL, msg, 33U,
					(uint32_t)(us_now / 1000U)), 0);
	while (j1939_tp_tx_busy(&tx)) {
		us_now += 100U;
		(void)j1939_tp_tx_poll(&tx, (uint32_t)(us_now / 1000U));
	}
	zassert_equal(nf, 6U);
	for (size_t i = 1; i < nf; i++) {
		const uint64_t gap = us_sent[i] - us_sent[i - 1U];

		min_gap = (gap < min_gap) ? gap : min_gap;
	}
	return min_gap;
}

ZTEST(j1939_tp, test_bam_gap_at_sub_ms_resolution)
{
	/* a truncating clock makes the gap short by the dropped fraction */
	zassert_true(bam_min_gap_us(us_clock_floor) < 50000U);
	/* rounded up (as the app's clock), every gap is at least 50 ms */
	const uint64_t g = bam_min_gap_us(us_clock_ceil);

	zassert_true(g >= 50000U, "min gap %u us", (unsigned)g);
	zassert_true(g < 51000U, "min gap %u us", (unsigned)g);
}

/* RTS with nobody answering: time from the RTS to the Abort, in us. */
static uint64_t t3_us(uint32_t (*clk)(void))
{
	nf = 0U;
	j1939_tp_tx_init(&tx, us_send, NULL, 50U);
	j1939_tp_tx_set_clock(&tx, clk);
	us_now = 1000600U;
	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 20U, (uint32_t)(us_now / 1000U)),
		      0);
	while (j1939_tp_tx_busy(&tx)) {
		us_now += 100U;
		(void)j1939_tp_tx_poll(&tx, (uint32_t)(us_now / 1000U));
	}
	zassert_equal(nf, 2U);
	zassert_equal(frames[1].d[0], J1939_TP_ABORT);
	return us_sent[1] - us_sent[0];
}

ZTEST(j1939_tp, test_t3_at_sub_ms_resolution)
{
	zassert_true(t3_us(us_clock_floor) < 1250000U);
	const uint64_t t = t3_us(us_clock_ceil);

	zassert_true(t >= 1250000U && t < 1251000U, "T3 %u us", (unsigned)t);
}

ZTEST(j1939_tp, test_bam_gap_clamped)
{
	j1939_tp_tx_init(&tx, fake_send, NULL, 10U);
	zassert_equal(tx.bam_gap_ms, J1939_TP_BAM_GAP_MIN_MS);
	j1939_tp_tx_init(&tx, fake_send, NULL, 500U);
	zassert_equal(tx.bam_gap_ms, J1939_TP_BAM_GAP_MAX_MS);
}

ZTEST(j1939_tp, test_cmdt_windows_and_eoma)
{
	const size_t len = 40U; /* 6 packets */

	zassert_equal(j1939_tp_tx_start(&tx, PGN, SA, DA, msg, len, 0U), 0);
	zassert_mem_equal(frames[0].d, ((uint8_t[]){16, 40, 0, 6, 0xFF, 0xDA, 0xFE, 0x00}), 8);
	zassert_equal(da_of(frames[0].id), DA);
	zassert_equal(tx.state, J1939_TP_WAIT_CTS);

	cm(J1939_TP_CTS, 2U, 1U, 10U); /* packets 1-2 */
	zassert_equal(j1939_tp_tx_poll(&tx, 10U), J1939_TP_NONE);
	zassert_equal(nf, 3U);
	cm(J1939_TP_CTS, 10U, 3U, 20U); /* more than left: 3-6 */
	j1939_tp_tx_poll(&tx, 20U);
	zassert_equal(nf, 7U);
	zassert_equal(frames[6].d[0], 6U);
	zassert_true(j1939_tp_tx_busy(&tx), "waits for EOMA");
	cm(J1939_TP_EOMA, 40U, 0U, 30U);
	zassert_equal(j1939_tp_tx_poll(&tx, 30U), J1939_TP_DONE);
	check_payload(len);
	zassert_equal(tx.stats.retransmits, 0U);
}

ZTEST(j1939_tp, test_cmdt_retransmit_after_loss)
{
	const size_t len = 33U;

	j1939_tp_tx_start(&tx, PGN, SA, DA, msg, len, 0U);
	cm(J1939_TP_CTS, 5U, 1U, 5U);
	j1939_tp_tx_poll(&tx, 5U);
	zassert_equal(nf, 6U);
	/* the receiver lost packet 3: it asks for 3 again */
	cm(J1939_TP_CTS, 1U, 3U, 20U);
	j1939_tp_tx_poll(&tx, 20U);
	zassert_equal(nf, 7U);
	zassert_equal(frames[6].d[0], 3U);
	zassert_equal(tx.stats.retransmits, 1U);
	cm(J1939_TP_EOMA, 33U, 0U, 30U);
	zassert_equal(j1939_tp_tx_poll(&tx, 30U), J1939_TP_DONE);
}

ZTEST(j1939_tp, test_cmdt_t3_timeout)
{
	j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 20U, 0U);
	zassert_equal(j1939_tp_tx_poll(&tx, J1939_TP_T3_MS - 1U), J1939_TP_NONE);
	zassert_equal(j1939_tp_tx_poll(&tx, J1939_TP_T3_MS), J1939_TP_TIMED_OUT);
	zassert_equal(nf, 2U);
	zassert_mem_equal(frames[1].d, ((uint8_t[]){255, 3, 0xFF, 0xFF, 0xFF, 0xDA, 0xFE, 0x00}), 8,
			  "Abort, reason 3 (timeout)");
	zassert_equal(tx.stats.timeouts, 1U);
	zassert_false(j1939_tp_tx_busy(&tx));
}

ZTEST(j1939_tp, test_cmdt_hold_then_t4)
{
	j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 20U, 0U);
	cm(J1939_TP_CTS, 0U, 0xFFU, 100U); /* hold */
	zassert_equal(j1939_tp_tx_poll(&tx, 100U + J1939_TP_T4_MS - 1U), J1939_TP_NONE);
	zassert_equal(nf, 1U, "no data while held");
	zassert_equal(j1939_tp_tx_poll(&tx, 100U + J1939_TP_T4_MS), J1939_TP_TIMED_OUT);
}

ZTEST(j1939_tp, test_cmdt_abort_from_receiver)
{
	j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 33U, 0U);
	cm(J1939_TP_CTS, 2U, 1U, 5U);
	j1939_tp_tx_poll(&tx, 5U);
	cm(J1939_TP_ABORT, J1939_ABORT_RESOURCES, 0xFFU, 10U);
	zassert_equal(j1939_tp_tx_poll(&tx, 10U), J1939_TP_ABORTED_RX);
	zassert_equal(tx.last_abort_reason, J1939_ABORT_RESOURCES);
	const size_t before = nf;

	j1939_tp_tx_poll(&tx, 5000U);
	zassert_equal(nf, before, "nothing sent after the abort");
	zassert_equal(tx.stats.aborted_rx, 1U);
}

ZTEST(j1939_tp, test_cmdt_ignores_foreign_and_bad_seq)
{
	const uint8_t other_pgn[8] = {17, 1, 1, 0xFF, 0xFF, 0xCA, 0xFE, 0x00};

	j1939_tp_tx_start(&tx, PGN, SA, DA, msg, 33U, 0U);
	j1939_tp_tx_on_cm(&tx, DA, other_pgn, 1U); /* CTS for another PGN */
	j1939_tp_tx_on_cm(&tx, 0x33U, (uint8_t[]){17, 1, 1, 0xFF, 0xFF, 0xDA, 0xFE, 0}, 1U);
	j1939_tp_tx_poll(&tx, 1U);
	zassert_equal(nf, 1U, "CTS from another node / PGN ignored");
	cm(J1939_TP_CTS, 1U, 9U, 2U); /* packet 9 does not exist */
	zassert_equal(j1939_tp_tx_poll(&tx, 2U), J1939_TP_ABORTED_RX);
	zassert_equal(frames[1].d[1], J1939_ABORT_BAD_SEQ);
}

ZTEST(j1939_tp, test_abort_payload)
{
	uint8_t d[8];

	j1939_tp_abort_payload(J1939_ABORT_TIMEOUT, 0x00FECAU, d);
	zassert_mem_equal(d, ((uint8_t[]){255, 3, 0xFF, 0xFF, 0xFF, 0xCA, 0xFE, 0x00}), 8);
}

ZTEST_SUITE(j1939_tp, NULL, NULL, reset, NULL, NULL);
