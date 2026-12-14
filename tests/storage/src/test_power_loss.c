/*
 * Power-loss recovery: power is cut inside a record program, inside a
 * sector-header program and inside a sector erase (flash simulator
 * callbacks), then the log is mounted again as after a reset.
 *
 * Invariant checked after every cut: every record whose append returned
 * success is still readable (unless the ring has since recycled its sector),
 * payloads are intact, sequence numbers strictly increase, and the log
 * accepts new records.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/ztest.h>

#include "common.h"

#define SECTORS (EVLOG_SIZE / 2048U)

static void before(void *f)
{
	ARG_UNUSED(f);
	t_len_mode = T_LEN_FIXED16;
	t_fresh();
}

/* Newest records that must survive any single cut: every sector but the
 * head and the one being erased, at the largest record size.
 */
static uint32_t min_retention(void)
{
	return (SECTORS - 2U) * evlog_records_per_sector(&t_log, EVLOG_MAX_PAYLOAD);
}

static void check_after_cut(int64_t last_acked)
{
	struct t_walk_res r;

	ff_power_on();
	zassert_ok(t_remount());
	const int n = t_walk(&r);

	zassert_true(n >= 0);
	zassert_true(r.content_ok, "payload mismatch");
	zassert_true(r.increasing, "sequence not increasing");
	if (last_acked >= 0) {
		/* the record being written may or may not have made it */
		zassert_true(r.last == last_acked || r.last == last_acked + 1,
			     "last %lld, acked %lld", r.last, last_acked);
		const uint32_t need = MIN((uint32_t)(last_acked + 1), min_retention());

		/* the newest acknowledged records are all there, without gaps */
		zassert_true(r.tail_run >= need, "tail run %u, need %u", r.tail_run, need);
	}
	/* the log keeps working */
	const int64_t seq = t_append();

	zassert_equal(seq, r.last + 1, "next seq %lld after last %lld", seq, r.last);
	/* (the append may have recycled the oldest sector) */
	zassert_true(t_walk(&r) >= (int)MIN((uint32_t)n + 1U, min_retention()));
	zassert_equal(r.last, seq);
	zassert_true(r.content_ok && r.increasing);
}

ZTEST(power_loss, test_cut_at_every_byte_of_a_record)
{
	const uint32_t rec = evlog_record_size(&t_log, 16U);

	for (int partial = 0; partial < 2; partial++) {
		for (uint32_t k = 0; k <= rec; k++) {
			t_fresh();
			for (uint32_t i = 0; i < 10U; i++) {
				zassert_true(t_append() >= 0);
			}
			ff_arm_program_cut(k, partial != 0);
			const int64_t ret = t_append();

			/* k == rec: the cut lands after the record (on the next write) */
			zassert_equal(ret >= 0, k == rec, "k %u partial %d ret %lld", k, partial,
				      ret);
			check_after_cut(ret >= 0 ? ret : 9);
			if (k >= EVLOG_REC_HDR_SIZE) {
				/* header complete: the bad record is skipped, the
				 * sector stays in use
				 */
				zassert_equal(t_log.stats.sectors_closed, 0U, "k %u", k);
			}
		}
	}
}

ZTEST(power_loss, test_cut_while_writing_sector_header)
{
	const uint32_t rps = evlog_records_per_sector(&t_log, 16U);

	for (uint32_t k = 0; k <= t_log.data_off; k++) {
		t_fresh();
		for (uint32_t i = 0; i < rps; i++) {
			zassert_true(t_append() >= 0);
		}
		/* the next append erases sector 1 and writes its header first;
		 * k == data_off cuts at the first byte of the record after it
		 */
		ff_arm_program_cut(k, true);
		zassert_true(t_append() < 0, "k %u", k);
		check_after_cut((int64_t)rps - 1);
	}
}

ZTEST(power_loss, test_cut_while_erasing_oldest_sector)
{
	static const uint32_t parts[][2] = {
		{0, 0}, {0, 1024}, {1024, 2048}, {0, 2040}, {16, 2048},
	};
	const uint32_t cap = SECTORS * evlog_records_per_sector(&t_log, 16U);

	for (size_t p = 0; p < ARRAY_SIZE(parts); p++) {
		t_fresh();
		/* wrap the ring so the erased sector holds the oldest records */
		int64_t last = -1;

		while (last < (int64_t)(2U * cap)) {
			last = t_append();
			zassert_true(last >= 0);
		}
		while (t_log.head_off + evlog_record_size(&t_log, 16U) <= 2048U) {
			last = t_append();
			zassert_true(last >= 0);
		}
		ff_arm_erase_cut(0, parts[p][0], parts[p][1]);
		zassert_true(t_append() < 0);
		check_after_cut(last);
	}
}

ZTEST(power_loss, test_random_power_cuts)
{
	int64_t acked = -1;
	uint32_t cuts = 0U;
	uint32_t erase_cuts = 0U;

	ff_srand(0xC0FFEEU);
	t_len_mode = T_LEN_VAR;
	for (uint32_t it = 0; it < 400U; it++) {
		const uint32_t n = 1U + ff_rand() % 150U;

		if ((ff_rand() % 8U) == 0U) {
			/* cut during one of the next three erases, page erased
			 * only up to a random double-word boundary
			 */
			const uint32_t k = ff_rand() % 3U;
			const uint32_t to = (ff_rand() % 2049U) & ~7U;

			ff_arm_erase_cut(k, 0, to);
			erase_cuts++;
		} else {
			/* cut after a random number of programmed bytes, the
			 * last byte possibly half-programmed
			 */
			const uint32_t bytes = ff_rand() % (n * 40U);
			const bool partial = (ff_rand() & 1U) != 0U;

			ff_arm_program_cut(bytes, partial);
		}
		for (uint32_t i = 0; i < n; i++) {
			const int64_t ret = t_append();

			if (ret < 0) {
				break;
			}
			zassert_true(ret > acked);
			acked = ret;
		}
		if (ff_is_off()) {
			cuts++;
		}
		check_after_cut(acked);
		acked = t_log.next_seq - 1; /* check_after_cut appended one */
	}
	TC_PRINT("random power cuts: %u iterations, %u cuts (%u armed during erase), "
		 "last seq %lld\n", 400U, cuts, erase_cuts, acked);
	zassert_true(cuts >= 300U, "only %u cuts", cuts);
}

static void *suite_setup(void)
{
	ff_init();
	return NULL;
}

ZTEST_SUITE(power_loss, NULL, suite_setup, before, NULL, NULL);
