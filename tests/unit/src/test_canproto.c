/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/ztest.h>

#include "motorctl/canproto.h"

#define NODE 3U

static const struct mc_can_limits lim = {
	.max_speed_rpm = 200.0f, .max_current_a = 1.5f, .max_duty = 0.95f,
};

ZTEST(canproto, test_crc8_check_value)
{
	/* CRC-8/SAE-J1850 catalogue check value */
	const uint8_t msg[] = "123456789";

	zassert_equal(mc_crc8_j1850(msg, 9U), 0x4BU);
}

ZTEST(canproto, test_cmd_roundtrip)
{
	const struct {
		enum mc_mode mode;
		float sp;
		float tol;
	} cases[] = {
		{MC_MODE_SPEED, 123.4f, 0.05f},
		{MC_MODE_SPEED, -199.9f, 0.05f},
		{MC_MODE_CURRENT, -1.234f, 0.0005f},
		{MC_MODE_VOLTAGE, 0.5f, 0.00005f},
		{MC_MODE_DISABLED, 0.0f, 0.0f},
		{MC_MODE_BRAKE, 0.0f, 0.0f},
	};

	for (size_t k = 0; k < ARRAY_SIZE(cases); k++) {
		struct mc_cmd in = {.mode = cases[k].mode, .flags = 0U, .setpoint = cases[k].sp,
				    .counter = (uint8_t)(k * 37U)};
		struct mc_cmd out;
		struct mc_can_frame f;

		mc_can_encode_cmd(NODE, &in, &f);
		zassert_equal(f.id, 0x203U);
		zassert_equal(f.dlc, 8U);
		zassert_equal(mc_can_decode_cmd(NODE, &f, &lim, &out), MC_CAN_OK, "case %d", k);
		zassert_equal(out.mode, in.mode);
		zassert_equal(out.counter, in.counter);
		zassert_within(out.setpoint, in.setpoint, cases[k].tol, "case %d", k);
	}
}

ZTEST(canproto, test_cmd_byte_layout)
{
	struct mc_cmd in = {.mode = MC_MODE_SPEED, .flags = MC_CMD_FLAG_CLEAR_FAULTS,
			    .setpoint = -12.3f, .counter = 7U};
	struct mc_can_frame f;

	mc_can_encode_cmd(NODE, &in, &f);
	/* -123 = 0xFF85 little-endian */
	zassert_equal(f.data[0], 1U);
	zassert_equal(f.data[1], 1U);
	zassert_equal(f.data[2], 0x85U);
	zassert_equal(f.data[3], 0xFFU);
	zassert_equal(f.data[4], 0U);
	zassert_equal(f.data[5], 0U);
	zassert_equal(f.data[6], 7U);
	zassert_equal(f.data[7], mc_crc8_j1850(f.data, 7U));
}

ZTEST(canproto, test_cmd_bounds)
{
	struct mc_cmd in = {.mode = MC_MODE_SPEED, .setpoint = 200.0f};
	struct mc_cmd out;
	struct mc_can_frame f;

	/* exactly at the limit is accepted */
	mc_can_encode_cmd(NODE, &in, &f);
	zassert_equal(mc_can_decode_cmd(NODE, &f, &lim, &out), MC_CAN_OK);

	in.setpoint = 200.1f;
	mc_can_encode_cmd(NODE, &in, &f);
	zassert_equal(mc_can_decode_cmd(NODE, &f, &lim, &out), MC_CAN_ERR_RANGE);

	/* encoding saturates at the int16 range instead of wrapping */
	in.setpoint = 5000.0f;
	mc_can_encode_cmd(NODE, &in, &f);
	zassert_equal(f.data[2] | (f.data[3] << 8), 0x7FFF);
	in.setpoint = -5000.0f;
	mc_can_encode_cmd(NODE, &in, &f);
	zassert_equal(f.data[2] | (f.data[3] << 8), 0x8000);
	zassert_equal(mc_can_decode_cmd(NODE, &f, &lim, &out), MC_CAN_ERR_RANGE);

	in.mode = MC_MODE_CURRENT;
	in.setpoint = 1.6f;
	mc_can_encode_cmd(NODE, &in, &f);
	zassert_equal(mc_can_decode_cmd(NODE, &f, &lim, &out), MC_CAN_ERR_RANGE);

	in.mode = MC_MODE_VOLTAGE;
	in.setpoint = -0.96f;
	mc_can_encode_cmd(NODE, &in, &f);
	zassert_equal(mc_can_decode_cmd(NODE, &f, &lim, &out), MC_CAN_ERR_RANGE);
}

ZTEST(canproto, test_cmd_rejects_bad_frames)
{
	struct mc_cmd in = {.mode = MC_MODE_SPEED, .setpoint = 50.0f, .counter = 1U};
	struct mc_cmd out;
	struct mc_can_frame f, g;

	mc_can_encode_cmd(NODE, &in, &f);

	g = f;
	zassert_equal(mc_can_decode_cmd(NODE + 1U, &g, &lim, &out), MC_CAN_ERR_ID, "other node");

	g = f;
	g.dlc = 7U;
	zassert_equal(mc_can_decode_cmd(NODE, &g, &lim, &out), MC_CAN_ERR_DLC);

	g = f;
	g.data[2] ^= 0x01U;
	zassert_equal(mc_can_decode_cmd(NODE, &g, &lim, &out), MC_CAN_ERR_CRC, "bit flip");

	g = f;
	g.data[0] = 9U;
	g.data[7] = mc_crc8_j1850(g.data, 7U);
	zassert_equal(mc_can_decode_cmd(NODE, &g, &lim, &out), MC_CAN_ERR_MODE);

	g = f;
	g.data[4] = 1U;
	g.data[7] = mc_crc8_j1850(g.data, 7U);
	zassert_equal(mc_can_decode_cmd(NODE, &g, &lim, &out), MC_CAN_ERR_RESERVED);

	g = f;
	g.data[1] = 0x80U;
	g.data[7] = mc_crc8_j1850(g.data, 7U);
	zassert_equal(mc_can_decode_cmd(NODE, &g, &lim, &out), MC_CAN_ERR_RESERVED);
}

ZTEST(canproto, test_telem_roundtrip)
{
	struct mc_telem in = {.speed_rpm = -87.65f, .current_a = 1.2345f, .vm_v = 12.003f,
			      .mode = MC_MODE_SPEED, .faults = 0x12U};
	struct mc_telem out;
	struct mc_can_frame f;

	mc_can_encode_telem(NODE, &in, &f);
	zassert_equal(f.id, 0x183U);
	zassert_equal(mc_can_decode_telem(NODE, &f, &out), MC_CAN_OK);
	zassert_within(out.speed_rpm, in.speed_rpm, 0.05f);
	zassert_within(out.current_a, in.current_a, 0.0005f);
	zassert_within(out.vm_v, in.vm_v, 0.0005f);
	zassert_equal(out.mode, in.mode);
	zassert_equal(out.faults, in.faults);

	/* VM saturates at 65.535 V and never goes negative */
	in.vm_v = 80.0f;
	mc_can_encode_telem(NODE, &in, &f);
	zassert_equal(mc_can_decode_telem(NODE, &f, &out), MC_CAN_OK);
	zassert_within(out.vm_v, 65.535f, 1e-3f);
	in.vm_v = -1.0f;
	mc_can_encode_telem(NODE, &in, &f);
	zassert_equal(mc_can_decode_telem(NODE, &f, &out), MC_CAN_OK);
	zassert_within(out.vm_v, 0.0f, 1e-6f);

	f.dlc = 6U;
	zassert_equal(mc_can_decode_telem(NODE, &f, &out), MC_CAN_ERR_DLC);
}

ZTEST(canproto, test_heartbeat_roundtrip)
{
	struct mc_heartbeat in = {.state = MC_STATE_RUNNING, .faults = 0x01U,
				  .uptime_ms = 0xDEADBEEFU, .cmd_count = 200U, .counter = 255U};
	struct mc_heartbeat out;
	struct mc_can_frame f;

	mc_can_encode_heartbeat(NODE, &in, &f);
	zassert_equal(f.id, 0x703U);
	zassert_equal(mc_can_decode_heartbeat(NODE, &f, &out), MC_CAN_OK);
	zassert_equal(out.state, in.state);
	zassert_equal(out.faults, in.faults);
	zassert_equal(out.uptime_ms, in.uptime_ms);
	zassert_equal(out.cmd_count, in.cmd_count);
	zassert_equal(out.counter, in.counter);
	zassert_equal(mc_can_decode_heartbeat(NODE + 1U, &f, &out), MC_CAN_ERR_ID);
}

ZTEST_SUITE(canproto, NULL, NULL, NULL, NULL, NULL);
