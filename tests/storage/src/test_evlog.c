/*
 * Event log on the flash simulator: format, CRC, wrap-around, recovery
 * after corruption, blank check, wear distribution.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "common.h"

#define SECTORS (EVLOG_SIZE / 2048U)

static void before(void *f)
{
	ARG_UNUSED(f);
	t_len_mode = T_LEN_FIXED16;
	t_fresh();
}

static uint32_t capacity16(void)
{
	return SECTORS * evlog_records_per_sector(&t_log, 16U);
}

/* Flash-device offset of record @p idx (0-based, fixed 16 B payload) in the
 * first sector of a freshly formatted log.
 */
static uint32_t rec_off(uint32_t idx)
{
	return EVLOG_OFF + t_log.data_off + idx * evlog_record_size(&t_log, 16U);
}

ZTEST(evlog, test_crc32_check_value)
{
	static const char s[] = "123456789";

	/* CRC-32/ISO-HDLC check value */
	zassert_equal(evlog_crc32(0U, s, 9), 0xCBF43926U);
	/* incremental == one shot */
	zassert_equal(evlog_crc32(evlog_crc32(0U, s, 4), &s[4], 5), 0xCBF43926U);
	zassert_equal(evlog_crc32(0U, s, 0), 0U);
}

ZTEST(evlog, test_geometry_from_devicetree)
{
	zassert_equal(t_fa.fl.sector_size, 2048U);
	zassert_equal(t_fa.fl.sector_count, SECTORS);
	zassert_equal(t_fa.fl.write_block, 8U);
	/* 8 B header + 16 B payload + 4 B CRC -> 32 B with 8 B program units */
	zassert_equal(evlog_record_size(&t_log, 16U), 32U);
	zassert_equal(t_log.data_off, 24U);
	zassert_equal(evlog_records_per_sector(&t_log, 16U), (2048U - 24U) / 32U);
}

ZTEST(evlog, test_blank_partition_is_formatted)
{
	struct t_walk_res r;

	zassert_equal(t_walk(&r), 0);
	zassert_equal(t_log.head, 0U);
	zassert_equal(t_log.state[0], EVLOG_SEC_VALID);
	zassert_equal(t_log.erase_count[0], 1U);
	zassert_equal(t_log.next_seq, 0U);
	for (uint32_t s = 1; s < SECTORS; s++) {
		zassert_equal(t_log.state[s], EVLOG_SEC_ERASED);
	}
}

ZTEST(evlog, test_append_walk_roundtrip_variable_length)
{
	struct t_walk_res r;

	t_len_mode = T_LEN_VAR;
	for (uint32_t i = 0; i < 200U; i++) {
		zassert_equal(t_append(), (int64_t)i);
	}
	zassert_equal(t_walk(&r), 200);
	zassert_true(r.content_ok);
	zassert_true(r.increasing);
	zassert_equal(r.first, 0);
	zassert_equal(r.last, 199);
	zassert_equal(r.tail_run, 200U);
}

ZTEST(evlog, test_rejects_bad_arguments)
{
	uint8_t big[EVLOG_MAX_PAYLOAD + 1] = {0};
	struct evlog bad;
	struct evlog_flash fl = t_fa.fl;

	zassert_equal(evlog_append(&t_log, 1, big, sizeof(big)), -EMSGSIZE);
	zassert_equal(evlog_append(&t_log, 1, NULL, 4), -EINVAL);
	zassert_equal(evlog_append(&t_log, 1, NULL, 0), 0); /* empty payload is fine */

	fl.sector_count = 1;
	zassert_equal(evlog_mount(&bad, &fl), -EINVAL);
	fl = t_fa.fl;
	fl.write_block = 3;
	zassert_equal(evlog_mount(&bad, &fl), -EINVAL);
	fl = t_fa.fl;
	fl.sector_count = EVLOG_MAX_SECTORS + 1;
	zassert_equal(evlog_mount(&bad, &fl), -EINVAL);
	zassert_equal(evlog_append(&bad, 1, big, 1), -EINVAL); /* not mounted */
}

ZTEST(evlog, test_remount_recovers_position_and_sequence)
{
	struct t_walk_res r;
	const uint32_t n = evlog_records_per_sector(&t_log, 16U) * 3U + 5U;

	for (uint32_t i = 0; i < n; i++) {
		zassert_true(t_append() >= 0);
	}
	const uint16_t head = t_log.head;
	const uint32_t head_off = t_log.head_off;

	zassert_ok(t_remount());
	zassert_equal(t_log.head, head);
	zassert_equal(t_log.head_off, head_off);
	zassert_equal(t_log.next_seq, n);
	zassert_equal(t_log.stats.torn_records, 0U);
	zassert_equal(t_append(), (int64_t)n);
	zassert_equal(t_walk(&r), (int)n + 1);
	zassert_true(r.content_ok && r.increasing);
}

ZTEST(evlog, test_wraparound_keeps_newest_records)
{
	struct t_walk_res r;
	const uint32_t rps = evlog_records_per_sector(&t_log, 16U);
	const uint32_t n = 5U * capacity16() + 17U;

	for (uint32_t i = 0; i < n; i++) {
		zassert_equal(t_append(), (int64_t)i);
	}
	const int cnt = t_walk(&r);

	/* retention: all full sectors but the one erased next, plus the head */
	zassert_true(cnt >= (int)((SECTORS - 1U) * rps), "kept %d", cnt);
	zassert_true(cnt <= (int)(SECTORS * rps), "kept %d", cnt);
	zassert_equal(r.last, (int64_t)n - 1);
	zassert_equal(r.first, (int64_t)n - cnt);
	zassert_equal(r.tail_run, (uint32_t)cnt);
	zassert_true(r.content_ok);

	/* and the same after a reboot */
	zassert_ok(t_remount());
	zassert_equal(t_walk(&r), cnt);
	zassert_equal(t_log.next_seq, n);
}

ZTEST(evlog, test_crc_detects_payload_bit_flip)
{
	struct t_walk_res r;

	for (uint32_t i = 0; i < 10U; i++) {
		zassert_true(t_append() >= 0);
	}
	/* NOR bit error: one programmed 1 reads as 0, payload byte 3 of #4 */
	ff_mem()[rec_off(4) + EVLOG_REC_HDR_SIZE + 3] ^= 0x10U;

	zassert_equal(t_walk(&r), 9);
	zassert_true(r.content_ok);
	zassert_equal(t_log.stats.skipped_records, 1U);
	zassert_equal(r.tail_run, 5U); /* 5..9 */

	/* mount steps over it (header intact) and keeps appending here */
	zassert_ok(t_remount());
	zassert_equal(t_log.stats.torn_records, 1U);
	zassert_equal(t_log.stats.sectors_closed, 0U);
	zassert_equal(t_log.next_seq, 10U);
	zassert_equal(t_append(), 10);
	zassert_equal(t_walk(&r), 10);
}

ZTEST(evlog, test_crc_detects_bit_flip_in_crc_field)
{
	struct t_walk_res r;

	for (uint32_t i = 0; i < 3U; i++) {
		zassert_true(t_append() >= 0);
	}
	ff_mem()[rec_off(2) + EVLOG_REC_HDR_SIZE + 16U] ^= 0x01U;
	zassert_ok(t_remount());
	zassert_equal(t_walk(&r), 2);
	zassert_equal(t_log.next_seq, 2U); /* the bad record's number is reused */
	zassert_equal(t_append(), 2);
	zassert_equal(t_walk(&r), 3);
	zassert_true(r.content_ok && r.increasing);
}

ZTEST(evlog, test_corrupt_header_closes_head_sector)
{
	struct t_walk_res r;

	for (uint32_t i = 0; i < 10U; i++) {
		zassert_true(t_append() >= 0);
	}
	ff_mem()[rec_off(6)] ^= 0x04U; /* length byte of #6 */
	zassert_ok(t_remount());
	zassert_equal(t_log.stats.torn_records, 1U);
	zassert_equal(t_log.stats.sectors_closed, 1U);
	zassert_equal(t_walk(&r), 6); /* record boundaries after #6 are unknown */

	/* the next record goes to a new sector, not after the bad header */
	zassert_equal(t_append(), 6);
	zassert_equal(t_log.head, 1U);
	zassert_equal(t_walk(&r), 7);
	zassert_true(r.increasing && r.content_ok);
}

ZTEST(evlog, test_blank_check_skips_dirty_free_space)
{
	struct t_walk_res r;

	for (uint32_t i = 0; i < 4U; i++) {
		zassert_true(t_append() >= 0);
	}
	/* stray programmed byte in the free area right after the data */
	ff_mem()[rec_off(4) + 5U] = 0x00U;
	zassert_equal(t_append(), 4);
	zassert_equal(t_log.stats.sectors_closed, 1U);
	zassert_equal(t_log.head, 1U);
	zassert_equal(t_walk(&r), 5);
	zassert_true(r.content_ok && r.increasing);
}

ZTEST(evlog, test_corrupt_sector_header_is_ignored)
{
	struct t_walk_res r;
	const uint32_t rps = evlog_records_per_sector(&t_log, 16U);

	for (uint32_t i = 0; i < rps + 3U; i++) {
		zassert_true(t_append() >= 0);
	}
	/* damage sector 0's header: its records are no longer trusted */
	ff_mem()[EVLOG_OFF + 9U] ^= 0x02U;
	zassert_ok(t_remount());
	zassert_equal(t_log.stats.corrupt_sectors, 1U);
	zassert_equal(t_log.state[0], EVLOG_SEC_CORRUPT);
	zassert_equal(t_walk(&r), 3);
	zassert_equal(r.first, (int64_t)rps);
	zassert_true(r.content_ok);
}

ZTEST(evlog, test_format_clears_and_keeps_counting)
{
	struct t_walk_res r;

	for (uint32_t i = 0; i < 50U; i++) {
		zassert_true(t_append() >= 0);
	}
	zassert_ok(evlog_format(&t_log));
	zassert_equal(t_walk(&r), 0);
	zassert_equal(t_append(), 50);
	zassert_ok(t_remount());
	zassert_equal(t_walk(&r), 1);
	zassert_equal(r.first, 50);
}

/* Partition content the log did not write (another application's data,
 * all zeros): every sector is reported corrupt, the log formats sector 0
 * and works normally; nothing is read back from the old content.
 */
static void check_foreign_content(uint8_t fill, bool random)
{
	struct t_walk_res r;

	ff_srand(0xBADC0DEU);
	for (uint32_t k = 0; k < EVLOG_SIZE; k++) {
		ff_mem()[EVLOG_OFF + k] = random ? (uint8_t)ff_rand() : fill;
	}
	zassert_ok(t_remount());
	zassert_equal(t_log.stats.corrupt_sectors, SECTORS);
	zassert_equal(t_log.head, 0U);
	zassert_equal(t_log.next_seq, 0U);
	zassert_equal(t_walk(&r), 0);

	/* sector 1 still holds foreign data: the ring erases it on entry */
	const uint32_t n = evlog_records_per_sector(&t_log, 16U) + 3U;

	for (uint32_t i = 0; i < n; i++) {
		zassert_equal(t_append(), (int64_t)i);
	}
	zassert_equal(t_log.head, 1U);
	zassert_ok(t_remount());
	zassert_equal(t_walk(&r), (int)n);
	zassert_true(r.content_ok && r.increasing);
	zassert_equal(t_log.stats.corrupt_sectors, SECTORS - 2U);
}

ZTEST(evlog, test_random_partition_content_is_reformatted)
{
	check_foreign_content(0U, true);
}

ZTEST(evlog, test_all_zero_partition_is_reformatted)
{
	check_foreign_content(0x00U, false);
}

ZTEST(evlog, test_failed_format_does_not_lose_later_appends)
{
	struct t_walk_res r;
	const uint32_t rps = evlog_records_per_sector(&t_log, 16U);

	/* head in sector 1, which format erases first */
	for (uint32_t i = 0; i < rps + 3U; i++) {
		zassert_true(t_append() >= 0);
	}
	zassert_equal(t_log.head, 1U);

	/* the second erase (sector 2) fails; the system keeps running */
	ff_arm_erase_cut(1, 0, 0);
	zassert_equal(evlog_format(&t_log), -EIO);
	ff_power_on();

	const int64_t seq = t_append();

	zassert_true(seq >= 0);
	zassert_ok(t_remount());
	zassert_true(t_walk(&r) >= 1);
	zassert_equal(r.last, seq, "acknowledged record %lld lost (last %lld)", seq, r.last);
	zassert_true(r.content_ok && r.increasing);
}

ZTEST(evlog, test_wear_is_uniform_round_robin)
{
	uint32_t before_cnt[SECTORS];
	uint32_t lo, hi;
	const uint32_t passes = 20U;

	for (uint32_t s = 0; s < SECTORS; s++) {
		before_cnt[s] = ff_page_erases(EVLOG_OFF + s * 2048U);
	}
	for (uint32_t i = 0; i < passes * capacity16(); i++) {
		zassert_true(t_append() >= 0);
	}

	/* erase counts kept in the sector headers ... */
	evlog_erase_count_range(&t_log, &lo, &hi);
	zassert_true(hi - lo <= 1U, "erase counts %u..%u", lo, hi);
	zassert_true(lo >= passes - 1U);

	/* ... agree with the driver-level counters */
	for (uint32_t s = 0; s < SECTORS; s++) {
		const uint32_t drv = ff_page_erases(EVLOG_OFF + s * 2048U) - before_cnt[s];

		/* sector 0 was erased once more by the mount (format) before
		 * the snapshot
		 */
		zassert_equal(drv + (s == 0U ? 1U : 0U), t_log.erase_count[s],
			      "sector %u: driver %u, header %u", s, drv, t_log.erase_count[s]);
	}

	/* and survive a reboot */
	zassert_ok(t_remount());
	uint32_t lo2, hi2;

	evlog_erase_count_range(&t_log, &lo2, &hi2);
	zassert_equal(lo2, lo);
	zassert_equal(hi2, hi);
}

static void *suite_setup(void)
{
	ff_init();
	return NULL;
}

ZTEST_SUITE(evlog, NULL, suite_setup, before, NULL, NULL);
