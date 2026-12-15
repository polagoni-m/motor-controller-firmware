/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include "ble_codec.h"

static void put16(uint8_t *b, uint16_t v)
{
	b[0] = (uint8_t)v;
	b[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *b, uint32_t v)
{
	put16(b, (uint16_t)v);
	put16(b + 2, (uint16_t)(v >> 16));
}

static uint16_t get16(const uint8_t *b)
{
	return (uint16_t)(b[0] | ((uint16_t)b[1] << 8));
}

static uint32_t get32(const uint8_t *b)
{
	return (uint32_t)get16(b) | ((uint32_t)get16(b + 2) << 16);
}

int16_t ble_sat16(float v)
{
	if (isnan(v)) {
		return 0;
	}
	v = roundf(v);
	if (v > 32767.0f) {
		return INT16_MAX;
	}
	if (v < -32768.0f) {
		return INT16_MIN;
	}
	return (int16_t)v;
}

uint16_t ble_satu16(float v)
{
	if (isnan(v)) {
		return 0U;
	}
	v = roundf(v);
	if (v > 65535.0f) {
		return UINT16_MAX;
	}
	if (v < 0.0f) {
		return 0U;
	}
	return (uint16_t)v;
}

void ble_telem_encode(const struct ble_telem *t, uint8_t out[BLE_TELEM_SIZE])
{
	put16(&out[0], t->seq);
	put32(&out[2], t->t_us);
	put16(&out[6], (uint16_t)t->speed_drpm);
	put16(&out[8], (uint16_t)t->current_ma);
	put16(&out[10], t->vm_mv);
	put16(&out[12], (uint16_t)t->temp_cdeg);
	out[14] = t->faults;
	out[15] = t->mode;
	out[16] = t->state;
	put16(&out[17], t->dropped);
}

int ble_telem_decode(const uint8_t *b, size_t len, struct ble_telem *t)
{
	if (len != BLE_TELEM_SIZE) {
		return BLE_CODEC_ERR_LEN;
	}
	t->seq = get16(&b[0]);
	t->t_us = get32(&b[2]);
	t->speed_drpm = (int16_t)get16(&b[6]);
	t->current_ma = (int16_t)get16(&b[8]);
	t->vm_mv = get16(&b[10]);
	t->temp_cdeg = (int16_t)get16(&b[12]);
	t->faults = b[14];
	t->mode = b[15];
	t->state = b[16];
	t->dropped = get16(&b[17]);
	return BLE_CODEC_OK;
}

size_t ble_param_size(enum ble_param id)
{
	switch (id) {
	case BLE_PARAM_NODE_ID:
		return 1U;
	case BLE_PARAM_I_MAX:
	case BLE_PARAM_SPEED_BW:
	case BLE_PARAM_SP_WEIGHT:
		return 2U;
	default:
		return 0U;
	}
}

size_t ble_param_encode(enum ble_param id, const struct ble_param_values *v, uint8_t *out)
{
	switch (id) {
	case BLE_PARAM_NODE_ID:
		out[0] = v->node_id;
		return 1U;
	case BLE_PARAM_I_MAX:
		put16(out, ble_satu16(v->i_max * 1000.0f));
		return 2U;
	case BLE_PARAM_SPEED_BW:
		put16(out, ble_satu16(v->speed_bw_hz * 100.0f));
		return 2U;
	case BLE_PARAM_SP_WEIGHT:
		put16(out, ble_satu16(v->speed_sp_weight * 1000.0f));
		return 2U;
	default:
		return 0U;
	}
}

int ble_param_decode(enum ble_param id, const uint8_t *buf, size_t len, size_t offset,
		     struct ble_param_values *v)
{
	const size_t n = ble_param_size(id);

	if (offset != 0U) {
		return BLE_CODEC_ERR_OFFSET;
	}
	if (n == 0U || len != n) {
		return BLE_CODEC_ERR_LEN;
	}
	/* Divisions (not multiplications by 0.001f) so that e.g. 100 mA gives
	 * exactly the float nearest to 0.1, the limit storage_params_valid()
	 * compares with.
	 */
	switch (id) {
	case BLE_PARAM_NODE_ID:
		v->node_id = buf[0];
		break;
	case BLE_PARAM_I_MAX:
		v->i_max = (float)get16(buf) / 1000.0f;
		break;
	case BLE_PARAM_SPEED_BW:
		v->speed_bw_hz = (float)get16(buf) / 100.0f;
		break;
	case BLE_PARAM_SP_WEIGHT:
		v->speed_sp_weight = (float)get16(buf) / 1000.0f;
		break;
	default:
		return BLE_CODEC_ERR_LEN;
	}
	return BLE_CODEC_OK;
}

int ble_ctl_decode(const uint8_t *b, size_t len, struct ble_ctl_cmd *cmd)
{
	if (len < 1U) {
		return BLE_CODEC_ERR_LEN;
	}
	cmd->op = (enum ble_ctl_op)b[0];
	cmd->arg = 0;
	switch (b[0]) {
	case BLE_CTL_SET_SPEED:
		if (len != 3U) {
			return BLE_CODEC_ERR_LEN;
		}
		cmd->arg = (int16_t)get16(&b[1]);
		return BLE_CODEC_OK;
	case BLE_CTL_STOP:
	case BLE_CTL_CLEAR_FAULTS:
		return len == 1U ? BLE_CODEC_OK : BLE_CODEC_ERR_LEN;
	case BLE_CTL_TELEM_PERIOD:
		if (len != 3U) {
			return BLE_CODEC_ERR_LEN;
		}
		cmd->arg = get16(&b[1]);
		if (cmd->arg < (int32_t)BLE_TELEM_PERIOD_MIN_MS ||
		    cmd->arg > (int32_t)BLE_TELEM_PERIOD_MAX_MS) {
			return BLE_CODEC_ERR_RANGE;
		}
		return BLE_CODEC_OK;
	default:
		return BLE_CODEC_ERR_OPCODE;
	}
}

static uint8_t pattern(uint32_t seq, size_t i)
{
	return (uint8_t)(seq * 31U + (uint32_t)i * 7U + 0x5aU);
}

void ble_stream_fill(uint32_t seq, uint8_t *buf, size_t len)
{
	put32(buf, seq);
	for (size_t i = BLE_STREAM_HDR; i < len; i++) {
		buf[i] = pattern(seq, i);
	}
}

int64_t ble_stream_check(const uint8_t *buf, size_t len)
{
	if (len < BLE_STREAM_HDR) {
		return -1;
	}
	const uint32_t seq = get32(buf);

	for (size_t i = BLE_STREAM_HDR; i < len; i++) {
		if (buf[i] != pattern(seq, i)) {
			return -1;
		}
	}
	return (int64_t)seq;
}
