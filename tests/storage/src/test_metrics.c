/*
 * Flash cost of the event log on the native_sim flash simulator, counted
 * at the driver (bytes programmed, page erases) and by the log itself
 * (bytes read). Printed as "METRIC <name> <value>" lines for
 * results/storage/; the asserts pin the numbers the layout implies.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/ztest.h>

#include "common.h"

#define SECTORS (EVLOG_SIZE / 2048U)

static uint32_t evlog_page_erases(void)
{
	uint32_t n = 0U;

	for (uint32_t s = 0; s < SECTORS; s++) {
		n += ff_page_erases(EVLOG_OFF + s * 2048U);
	}
	return n;
}

ZTEST(metrics, test_event_log_flash_cost)
{
	struct t_walk_res r;

	ff_power_on();
	t_len_mode = T_LEN_FIXED16;
	t_fresh();

	const uint32_t rec = evlog_record_size(&t_log, 16U);
	const uint32_t rps = evlog_records_per_sector(&t_log, 16U);
	const uint32_t cap = SECTORS * rps;
	const uint32_t n = 10U * cap;

	TC_PRINT("METRIC evlog_sectors %u\n", SECTORS);
	TC_PRINT("METRIC evlog_sector_bytes %u\n", 2048U);
	TC_PRINT("METRIC evlog_record_bytes_16B_payload %u\n", rec);
	TC_PRINT("METRIC evlog_records_per_sector %u\n", rps);
	TC_PRINT("METRIC evlog_capacity_records %u\n", cap);
	zassert_equal(rec, 32U);
	zassert_equal(rps, 63U);

	const uint32_t prog0 = ff_bytes_programmed();
	const uint32_t er0 = evlog_page_erases();

	for (uint32_t i = 0; i < n; i++) {
		zassert_true(t_append() >= 0);
	}
	const uint32_t prog = ff_bytes_programmed() - prog0;
	const uint32_t er = evlog_page_erases() - er0;

	TC_PRINT("METRIC evlog_appends %u\n", n);
	TC_PRINT("METRIC evlog_bytes_programmed %u\n", prog);
	TC_PRINT("METRIC evlog_page_erases %u\n", er);
	/* one 32 B record per event plus a 24 B header per opened sector */
	zassert_equal(prog, n * rec + er * t_log.data_off);
	/* one erase per 63 events once the ring has wrapped */
	zassert_true(er >= n / rps - 1U && er <= n / rps + 1U, "erases %u", er);

	const int kept = t_walk(&r);

	TC_PRINT("METRIC evlog_records_kept_after_wrap %d\n", kept);
	zassert_true(kept >= (int)((SECTORS - 1U) * rps) && kept <= (int)cap);
	zassert_equal(r.last, (int64_t)n - 1);

	/* reboot cost: mount reads every sector header and scans the head */
	zassert_ok(t_remount());
	TC_PRINT("METRIC evlog_mount_bytes_read_full_log %u\n", t_log.stats.read_bytes);
	t_log.stats.read_bytes = 0U;
	zassert_equal(t_walk(&r), kept);
	TC_PRINT("METRIC evlog_walk_bytes_read_full_log %u\n", t_log.stats.read_bytes);

	uint32_t lo, hi;

	evlog_erase_count_range(&t_log, &lo, &hi);
	TC_PRINT("METRIC evlog_erase_count_min %u\n", lo);
	TC_PRINT("METRIC evlog_erase_count_max %u\n", hi);
	zassert_true(hi - lo <= 1U);
}

static void *suite_setup(void)
{
	ff_init();
	return NULL;
}

ZTEST_SUITE(metrics, NULL, suite_setup, NULL, NULL, NULL);
