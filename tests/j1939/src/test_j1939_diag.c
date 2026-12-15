/*
 * J1939 diagnostic state: fault bits -> DM1 / DM2, occurrence counts, lamps.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/ztest.h>

#include "j1939/j1939_diag.h"

#define F_OC BIT(0)
#define F_UV BIT(2)
#define F_TO BIT(4)

static const struct j1939_diag_map map[] = {
	{F_OC, 520192U, 6U, J1939_DIAG_LAMP_RED},
	{F_UV, 168U, 1U, J1939_DIAG_LAMP_AMBER},
	{F_TO, 520194U, 9U, J1939_DIAG_LAMP_AMBER},
};

static struct j1939_diag d;

static void reset(void *f)
{
	ARG_UNUSED(f);
	j1939_diag_init(&d, map, ARRAY_SIZE(map));
}

ZTEST(j1939_diag, test_healthy)
{
	uint8_t b[16];
	struct j1939_lamps l;

	zassert_false(j1939_diag_update(&d, 0U));
	zassert_false(j1939_diag_update(&d, BIT(7)), "unmapped bit ignored");
	zassert_equal(j1939_diag_dm1(&d, b, sizeof(b)), 8);
	zassert_mem_equal(b, ((uint8_t[]){0x00, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF}), 8);
	j1939_diag_lamps(&d, &l);
	zassert_equal(l.red + l.amber + l.mil + l.prot, 0);
}

ZTEST(j1939_diag, test_occurrence_and_previous)
{
	uint8_t b[16];
	struct j1939_lamps l;
	struct j1939_dtc dtc[3];

	zassert_true(j1939_diag_update(&d, F_UV));
	zassert_false(j1939_diag_update(&d, F_UV), "no change, no event");
	zassert_equal(j1939_diag_dm1(&d, b, sizeof(b)), 8);
	zassert_equal(j1939_dm_decode(b, 8U, &l, dtc, 3U), 1);
	zassert_equal(dtc[0].spn, 168U);
	zassert_equal(dtc[0].fmi, 1U);
	zassert_equal(dtc[0].oc, 1U);
	zassert_equal(l.amber, 1U);
	zassert_equal(l.red, 0U);

	/* clears: DM1 empty, DM2 lists it */
	zassert_true(j1939_diag_update(&d, 0U));
	j1939_diag_dm1(&d, b, sizeof(b));
	zassert_equal(j1939_dm_decode(b, 8U, &l, dtc, 3U), 0);
	j1939_diag_dm2(&d, b, sizeof(b));
	zassert_equal(j1939_dm_decode(b, 8U, &l, dtc, 3U), 1);
	zassert_equal(dtc[0].spn, 168U);

	/* comes back: occurrence count 2, no longer previously active */
	j1939_diag_update(&d, F_UV);
	j1939_diag_dm1(&d, b, sizeof(b));
	j1939_dm_decode(b, 8U, &l, dtc, 3U);
	zassert_equal(dtc[0].oc, 2U);
	zassert_equal(d.previous, 0U);
}

ZTEST(j1939_diag, test_multiple_needs_transport)
{
	uint8_t b[2U + 4U * J1939_DIAG_MAX];
	struct j1939_lamps l;
	struct j1939_dtc dtc[3];

	j1939_diag_update(&d, F_OC | F_TO);
	zassert_equal(j1939_diag_active_count(&d), 2U);
	zassert_equal(j1939_diag_dm1(&d, b, sizeof(b)), 10, "2 DTCs = 10 bytes: BAM");
	zassert_equal(j1939_dm_decode(b, 10U, &l, dtc, 3U), 2);
	zassert_equal(dtc[0].spn, 520192U);
	zassert_equal(dtc[1].spn, 520194U);
	zassert_equal(l.red, 1U);
	zassert_equal(l.amber, 1U);
}

ZTEST(j1939_diag, test_dm3_clear_previous)
{
	uint8_t b[16];
	struct j1939_lamps l;
	struct j1939_dtc dtc[3];

	j1939_diag_update(&d, F_OC | F_UV);
	j1939_diag_update(&d, F_UV);
	j1939_diag_clear_previous(&d);
	j1939_diag_dm2(&d, b, sizeof(b));
	zassert_equal(j1939_dm_decode(b, 8U, &l, dtc, 3U), 0);
	j1939_diag_update(&d, F_UV | F_OC);
	j1939_diag_dm1(&d, b, sizeof(b));
	zassert_equal(j1939_dm_decode(b, 10U, &l, dtc, 3U), 2);
	zassert_equal(dtc[0].oc, 1U, "OC of a cleared DTC restarts");
	zassert_equal(dtc[1].oc, 1U, "active DTC keeps its count");
}

ZTEST(j1939_diag, test_occurrence_saturates)
{
	for (int i = 0; i < 200; i++) {
		j1939_diag_update(&d, F_TO);
		j1939_diag_update(&d, 0U);
	}
	zassert_equal(d.oc[2], J1939_OC_MAX);
}

ZTEST_SUITE(j1939_diag, NULL, NULL, reset, NULL, NULL);
