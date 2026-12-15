/*
 * Motor Service byte layout (app/src/ble_codec.c) and its agreement with
 * the stored-parameter range check (storage_params_valid()).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include <zephyr/ztest.h>

#include "ble_codec.h"
#include "motor.h"
#include "storage.h"

/* storage.c's monitor thread reads the controller status; not started here */
void motor_get_status(struct mc_ctrl_status *s)
{
	memset(s, 0, sizeof(*s));
}

ZTEST(ble_codec, test_telem_layout)
{
	const struct ble_telem t = {
		.seq = 0x1234,
		.t_us = 0xa1b2c3d4,
		.speed_drpm = -1200,
		.current_ma = 1500,
		.vm_mv = 12000,
		.temp_cdeg = 2500,
		.faults = 0x21,
		.mode = 1,
		.state = 2,
		.dropped = 7,
	};
	static const uint8_t expect[BLE_TELEM_SIZE] = {
		0x34, 0x12, 0xd4, 0xc3, 0xb2, 0xa1, 0x50, 0xfb, 0xdc, 0x05,
		0xe0, 0x2e, 0xc4, 0x09, 0x21, 0x01, 0x02, 0x07, 0x00,
	};
	uint8_t b[BLE_TELEM_SIZE];
	struct ble_telem d;

	ble_telem_encode(&t, b);
	zassert_mem_equal(b, expect, sizeof(b));
	zassert_equal(ble_telem_decode(b, sizeof(b), &d), BLE_CODEC_OK);
	zassert_equal(d.seq, t.seq);
	zassert_equal(d.t_us, t.t_us);
	zassert_equal(d.speed_drpm, t.speed_drpm);
	zassert_equal(d.current_ma, t.current_ma);
	zassert_equal(d.vm_mv, t.vm_mv);
	zassert_equal(d.temp_cdeg, t.temp_cdeg);
	zassert_equal(d.faults, t.faults);
	zassert_equal(d.mode, t.mode);
	zassert_equal(d.state, t.state);
	zassert_equal(d.dropped, t.dropped);
	zassert_equal(ble_telem_decode(b, sizeof(b) - 1U, &d), BLE_CODEC_ERR_LEN);
	zassert_equal(ble_telem_decode(b, sizeof(b) + 1U, &d), BLE_CODEC_ERR_LEN);
}

ZTEST(ble_codec, test_saturation)
{
	zassert_equal(ble_sat16(1199.6f), 1200);
	zassert_equal(ble_sat16(-1199.6f), -1200);
	zassert_equal(ble_sat16(1e9f), INT16_MAX);
	zassert_equal(ble_sat16(-1e9f), INT16_MIN);
	zassert_equal(ble_sat16(NAN), 0);
	zassert_equal(ble_sat16(INFINITY), INT16_MAX);
	zassert_equal(ble_satu16(-5.0f), 0U);
	zassert_equal(ble_satu16(70000.0f), UINT16_MAX);
	zassert_equal(ble_satu16(NAN), 0U);
}

static struct ble_param_values from_params(const struct motor_params *p)
{
	return (struct ble_param_values){p->node_id, p->i_max, p->speed_bw_hz,
					 p->speed_sp_weight};
}

static struct motor_params to_params(const struct ble_param_values *v)
{
	return (struct motor_params){v->node_id, v->i_max, v->speed_bw_hz, v->speed_sp_weight};
}

ZTEST(ble_codec, test_param_encode_defaults)
{
	struct motor_params p;
	uint8_t b[2];

	storage_params_default(&p);
	const struct ble_param_values v = from_params(&p);

	zassert_equal(ble_param_encode(BLE_PARAM_NODE_ID, &v, b), 1U);
	zassert_equal(b[0], CONFIG_MOTOR_NODE_ID);
	zassert_equal(ble_param_encode(BLE_PARAM_I_MAX, &v, b), 2U);
	zassert_equal(b[0] | (b[1] << 8), 1500);
	zassert_equal(ble_param_encode(BLE_PARAM_SPEED_BW, &v, b), 2U);
	zassert_equal(b[0] | (b[1] << 8), 1000);
	zassert_equal(ble_param_encode(BLE_PARAM_SP_WEIGHT, &v, b), 2U);
	zassert_equal(b[0] | (b[1] << 8), 500);
	zassert_equal(ble_param_size(BLE_PARAM_COUNT), 0U);
}

/* Decode a raw field into the defaults and run the storage range check. */
static bool accepted(enum ble_param id, uint16_t raw)
{
	struct motor_params p;
	uint8_t b[2] = {(uint8_t)raw, (uint8_t)(raw >> 8)};

	storage_params_default(&p);
	struct ble_param_values v = from_params(&p);

	zassert_equal(ble_param_decode(id, b, ble_param_size(id), 0, &v), BLE_CODEC_OK);
	p = to_params(&v);
	return storage_params_valid(&p);
}

/* The integer limits documented for the characteristics are exactly the
 * float limits of the parameter store: the boundary is accepted, one
 * step beyond it is not.
 */
ZTEST(ble_codec, test_param_boundaries_match_storage)
{
	zassert_true(accepted(BLE_PARAM_I_MAX, 100));
	zassert_true(accepted(BLE_PARAM_I_MAX, 1500));
	zassert_false(accepted(BLE_PARAM_I_MAX, 99));
	zassert_false(accepted(BLE_PARAM_I_MAX, 1501));
	zassert_true(accepted(BLE_PARAM_SPEED_BW, 200));
	zassert_true(accepted(BLE_PARAM_SPEED_BW, 1500));
	zassert_false(accepted(BLE_PARAM_SPEED_BW, 199));
	zassert_false(accepted(BLE_PARAM_SPEED_BW, 1501));
	zassert_true(accepted(BLE_PARAM_SP_WEIGHT, 0));
	zassert_true(accepted(BLE_PARAM_SP_WEIGHT, 1000));
	zassert_false(accepted(BLE_PARAM_SP_WEIGHT, 1001));
	zassert_true(accepted(BLE_PARAM_NODE_ID, 1));
	zassert_true(accepted(BLE_PARAM_NODE_ID, 127));
	zassert_false(accepted(BLE_PARAM_NODE_ID, 0));
	zassert_false(accepted(BLE_PARAM_NODE_ID, 128));
}

ZTEST(ble_codec, test_param_decode_errors)
{
	struct ble_param_values v = {1, 1.0f, 10.0f, 0.5f};
	const struct ble_param_values before = v;
	const uint8_t b[3] = {0x10, 0x04, 0x00};

	zassert_equal(ble_param_decode(BLE_PARAM_I_MAX, b, 2, 1, &v), BLE_CODEC_ERR_OFFSET);
	zassert_equal(ble_param_decode(BLE_PARAM_I_MAX, b, 1, 0, &v), BLE_CODEC_ERR_LEN);
	zassert_equal(ble_param_decode(BLE_PARAM_I_MAX, b, 3, 0, &v), BLE_CODEC_ERR_LEN);
	zassert_equal(ble_param_decode(BLE_PARAM_NODE_ID, b, 2, 0, &v), BLE_CODEC_ERR_LEN);
	zassert_equal(ble_param_decode(BLE_PARAM_COUNT, b, 2, 0, &v), BLE_CODEC_ERR_LEN);
	zassert_true(v.node_id == before.node_id && v.i_max == before.i_max &&
		     v.speed_bw_hz == before.speed_bw_hz &&
		     v.speed_sp_weight == before.speed_sp_weight,
		     "value changed on an error");
	zassert_equal(ble_param_decode(BLE_PARAM_I_MAX, b, 2, 0, &v), BLE_CODEC_OK);
	zassert_equal(v.i_max, 1.04f);
	zassert_equal(v.node_id, before.node_id);
}

ZTEST(ble_codec, test_control_decode)
{
	struct ble_ctl_cmd c;
	const uint8_t speed[3] = {BLE_CTL_SET_SPEED, 0x50, 0xfb}; /* -1200 */
	const uint8_t stop[1] = {BLE_CTL_STOP};
	const uint8_t clr[2] = {BLE_CTL_CLEAR_FAULTS, 0};
	const uint8_t per_ok[3] = {BLE_CTL_TELEM_PERIOD, 10, 0};
	const uint8_t per_lo[3] = {BLE_CTL_TELEM_PERIOD, 9, 0};
	const uint8_t per_hi[3] = {BLE_CTL_TELEM_PERIOD, 0xe9, 0x03}; /* 1001 */
	const uint8_t unknown[1] = {0x7f};

	zassert_equal(ble_ctl_decode(speed, 3, &c), BLE_CODEC_OK);
	zassert_equal(c.op, BLE_CTL_SET_SPEED);
	zassert_equal(c.arg, -1200);
	zassert_equal(ble_ctl_decode(speed, 2, &c), BLE_CODEC_ERR_LEN);
	zassert_equal(ble_ctl_decode(stop, 1, &c), BLE_CODEC_OK);
	zassert_equal(ble_ctl_decode(clr, 2, &c), BLE_CODEC_ERR_LEN);
	zassert_equal(ble_ctl_decode(clr, 1, &c), BLE_CODEC_OK);
	zassert_equal(ble_ctl_decode(per_ok, 3, &c), BLE_CODEC_OK);
	zassert_equal(c.arg, 10);
	zassert_equal(ble_ctl_decode(per_lo, 3, &c), BLE_CODEC_ERR_RANGE);
	zassert_equal(ble_ctl_decode(per_hi, 3, &c), BLE_CODEC_ERR_RANGE);
	zassert_equal(ble_ctl_decode(unknown, 1, &c), BLE_CODEC_ERR_OPCODE);
	zassert_equal(ble_ctl_decode(unknown, 0, &c), BLE_CODEC_ERR_LEN);
}

ZTEST(ble_codec, test_stream_pattern)
{
	uint8_t b[244];

	ble_stream_fill(0xdeadbeef, b, sizeof(b));
	zassert_equal(ble_stream_check(b, sizeof(b)), 0xdeadbeef);
	zassert_equal(ble_stream_check(b, BLE_STREAM_HDR), 0xdeadbeef);
	b[100] ^= 1U;
	zassert_equal(ble_stream_check(b, sizeof(b)), -1);
	zassert_equal(ble_stream_check(b, 3), -1);
	ble_stream_fill(1, b, 20);
	zassert_equal(ble_stream_check(b, 20), 1);
}

ZTEST_SUITE(ble_codec, NULL, NULL, NULL, NULL, NULL);
