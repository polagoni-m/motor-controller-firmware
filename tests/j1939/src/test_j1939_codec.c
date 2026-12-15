/*
 * J1939 identifier, DTC / DM1 and NAME packing.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>
#include <zephyr/ztest.h>

#include "j1939/j1939.h"

ZTEST(j1939_codec, test_id_pdu2_eec1)
{
	/* EEC1 (PGN 61444) from the engine (SA 0x00) at priority 3 */
	const struct j1939_id id = {.prio = 3U, .pgn = 0xF004U, .sa = 0x00U, .da = 0x12U};
	struct j1939_id out;

	zassert_equal(j1939_id_encode(&id), 0x0CF00400U);
	j1939_id_decode(0x0CF00400U, &out);
	zassert_equal(out.prio, 3U);
	zassert_equal(out.pgn, 0xF004U);
	zassert_equal(out.sa, 0x00U);
	zassert_equal(out.da, J1939_ADDR_GLOBAL, "PDU2 has no destination");
}

ZTEST(j1939_codec, test_id_pdu1_request)
{
	/* Request (PGN 59904) from the service tool 0xF9 to address 0x80 */
	const struct j1939_id id = {
		.prio = 6U, .pgn = J1939_PGN_REQUEST, .sa = 0xF9U, .da = 0x80U};
	struct j1939_id out;

	zassert_equal(j1939_id_encode(&id), 0x18EA80F9U);
	j1939_id_decode(0x18EA80F9U, &out);
	zassert_equal(out.pgn, J1939_PGN_REQUEST, "PS is the destination, not part of the PGN");
	zassert_equal(out.da, 0x80U);
	zassert_equal(out.sa, 0xF9U);
	zassert_true(j1939_pgn_is_pdu1(J1939_PGN_TP_CM));
	zassert_false(j1939_pgn_is_pdu1(J1939_PGN_DM1));
}

ZTEST(j1939_codec, test_id_data_page_roundtrip)
{
	/* every priority, a data-page-1 PGN and both PDU formats */
	const uint32_t pgns[] = {0x1F004U, 0x0EF00U, 0x0FECAU, 0x3FF10U, 0x00100U};

	for (uint8_t prio = 0U; prio < 8U; prio++) {
		for (size_t i = 0; i < ARRAY_SIZE(pgns); i++) {
			const struct j1939_id id = {
				.prio = prio, .pgn = pgns[i], .sa = 0x2AU, .da = 0x17U};
			struct j1939_id out;
			const uint32_t raw = j1939_id_encode(&id);

			zassert_true(raw <= 0x1FFFFFFFU);
			j1939_id_decode(raw, &out);
			zassert_equal(out.prio, prio);
			zassert_equal(out.pgn, pgns[i]);
			zassert_equal(out.sa, 0x2AU);
			zassert_equal(out.da, j1939_pgn_is_pdu1(pgns[i]) ? 0x17U : 0xFFU);
		}
	}
}

ZTEST(j1939_codec, test_dtc_pack_layout)
{
	uint8_t b[4];
	struct j1939_dtc d;

	/* SPN 168, FMI 1, OC 1 */
	j1939_dtc_pack(&(struct j1939_dtc){.spn = 168U, .fmi = 1U, .oc = 1U}, b);
	zassert_mem_equal(b, ((uint8_t[]){0xA8, 0x00, 0x01, 0x01}), 4);
	/* 19-bit SPN: the top 3 bits go to bits 5..7 of byte 3 */
	j1939_dtc_pack(&(struct j1939_dtc){.spn = 520192U, .fmi = 6U, .oc = 126U}, b);
	zassert_mem_equal(b, ((uint8_t[]){0x00, 0xF0, 0xE6, 0x7E}), 4);
	j1939_dtc_unpack(b, &d);
	zassert_equal(d.spn, 520192U);
	zassert_equal(d.fmi, 6U);
	zassert_equal(d.oc, 126U);
	/* max SPN and FMI survive a round trip */
	j1939_dtc_pack(&(struct j1939_dtc){.spn = J1939_SPN_MAX, .fmi = 31U, .oc = 127U}, b);
	j1939_dtc_unpack(b, &d);
	zassert_equal(d.spn, J1939_SPN_MAX);
	zassert_equal(d.fmi, 31U);
	zassert_equal(d.oc, 127U);
}

ZTEST(j1939_codec, test_dm1_no_dtc)
{
	const struct j1939_lamps l = {0};
	uint8_t b[8];
	struct j1939_lamps lo;
	struct j1939_dtc d[2];

	zassert_equal(j1939_dm_encode(&l, NULL, 0U, b, sizeof(b)), 8);
	zassert_mem_equal(b, ((uint8_t[]){0x00, 0xFF, 0, 0, 0, 0, 0xFF, 0xFF}), 8);
	zassert_equal(j1939_dm_decode(b, 8U, &lo, d, 2U), 0);
}

ZTEST(j1939_codec, test_dm1_one_and_many)
{
	const struct j1939_lamps l = {.mil = 0U, .red = 1U, .amber = 1U, .prot = 0U};
	const struct j1939_dtc in[3] = {
		{.spn = 520192U, .fmi = 6U, .oc = 2U},
		{.spn = 168U, .fmi = 1U, .oc = 1U},
		{.spn = 520194U, .fmi = 9U, .oc = 5U},
	};
	uint8_t b[32];
	struct j1939_lamps lo;
	struct j1939_dtc d[3];

	/* one DTC: single frame, padded */
	zassert_equal(j1939_dm_encode(&l, in, 1U, b, sizeof(b)), 8);
	zassert_equal(b[0], 0x14U, "red stop lamp bits 5-6, amber bits 3-4");
	zassert_equal(b[6], 0xFFU);
	zassert_equal(j1939_dm_decode(b, 8U, &lo, d, 3U), 1);
	zassert_equal(lo.red, 1U);
	zassert_equal(lo.amber, 1U);
	zassert_equal(d[0].spn, 520192U);

	/* three DTCs: 2 + 3 x 4 = 14 bytes (transport protocol) */
	zassert_equal(j1939_dm_encode(&l, in, 3U, b, sizeof(b)), 14);
	zassert_equal(j1939_dm_decode(b, 14U, &lo, d, 3U), 3);
	for (size_t i = 0; i < 3U; i++) {
		zassert_equal(d[i].spn, in[i].spn);
		zassert_equal(d[i].fmi, in[i].fmi);
		zassert_equal(d[i].oc, in[i].oc);
	}
	/* buffer too small, message too short */
	zassert_equal(j1939_dm_encode(&l, in, 3U, b, 13U), -1);
	zassert_equal(j1939_dm_decode(b, 5U, &lo, d, 3U), -1);
	/* more DTCs than the caller can store: counted, not written */
	zassert_equal(j1939_dm_decode(b, 14U, &lo, d, 1U), 3);
}

ZTEST(j1939_codec, test_name_fields)
{
	const struct j1939_name n = {
		.identity = 0x1A4BU,
		.mfr_code = 0x7FFU,
		.ecu_inst = 5U,
		.func_inst = 17U,
		.function = 0xFEU,
		.veh_sys = 0x55U,
		.veh_sys_inst = 9U,
		.ind_group = 3U,
		.arbitrary = true,
	};
	struct j1939_name o;
	const uint64_t raw = j1939_name_pack(&n);

	zassert_equal(raw & 0x1FFFFFU, 0x1A4BU);
	zassert_equal((raw >> 21) & 0x7FFU, 0x7FFU);
	zassert_equal(raw >> 63, 1U, "arbitrary-address bit is the MSB");
	j1939_name_unpack(raw, &o);
	zassert_mem_equal(&o.identity, &n.identity, sizeof(n.identity));
	zassert_equal(o.mfr_code, n.mfr_code);
	zassert_equal(o.ecu_inst, n.ecu_inst);
	zassert_equal(o.func_inst, n.func_inst);
	zassert_equal(o.function, n.function);
	zassert_equal(o.veh_sys, n.veh_sys);
	zassert_equal(o.veh_sys_inst, n.veh_sys_inst);
	zassert_equal(o.ind_group, n.ind_group);
	zassert_true(o.arbitrary);
}

ZTEST_SUITE(j1939_codec, NULL, NULL, NULL, NULL, NULL);
