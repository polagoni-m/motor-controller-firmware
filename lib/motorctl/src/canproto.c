/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include "motorctl/canproto.h"

uint8_t mc_crc8_j1850(const uint8_t *data, uint32_t len)
{
	uint8_t crc = 0xFFU;

	for (uint32_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x1DU) : (uint8_t)(crc << 1);
		}
	}
	return crc ^ 0xFFU;
}

static int16_t to_i16(float x)
{
	if (x != x) {
		return 0;
	}
	const float r = roundf(x);

	if (r > 32767.0f) {
		return INT16_MAX;
	}
	if (r < -32768.0f) {
		return INT16_MIN;
	}
	return (int16_t)r;
}

static uint16_t to_u16(float x)
{
	if (x != x || x <= 0.0f) {
		return 0U;
	}
	const float r = roundf(x);

	return (r > 65535.0f) ? UINT16_MAX : (uint16_t)r;
}

static void put_u16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xFFU);
	p[1] = (uint8_t)(v >> 8);
}

static uint16_t get_u16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put_u32(uint8_t *p, uint32_t v)
{
	put_u16(p, (uint16_t)(v & 0xFFFFU));
	put_u16(p + 2, (uint16_t)(v >> 16));
}

static uint32_t get_u32(const uint8_t *p)
{
	return (uint32_t)get_u16(p) | ((uint32_t)get_u16(p + 2) << 16);
}

static float setpoint_scale(enum mc_mode mode)
{
	switch (mode) {
	case MC_MODE_SPEED:
		return MC_CAN_SPEED_SCALE;
	case MC_MODE_CURRENT:
		return MC_CAN_CURRENT_SCALE;
	case MC_MODE_VOLTAGE:
		return MC_CAN_DUTY_SCALE;
	default:
		return 0.0f;
	}
}

void mc_can_encode_cmd(uint8_t node, const struct mc_cmd *cmd, struct mc_can_frame *f)
{
	memset(f, 0, sizeof(*f));
	f->id = MC_CAN_ID_CMD_BASE + (node & MC_CAN_NODE_MAX);
	f->dlc = 8U;
	f->data[0] = (uint8_t)cmd->mode;
	f->data[1] = cmd->flags;
	put_u16(&f->data[2], (uint16_t)to_i16(cmd->setpoint * setpoint_scale(cmd->mode)));
	f->data[6] = cmd->counter;
	f->data[7] = mc_crc8_j1850(f->data, 7U);
}

enum mc_can_err mc_can_decode_cmd(uint8_t node, const struct mc_can_frame *f,
				  const struct mc_can_limits *lim, struct mc_cmd *cmd)
{
	if (f->id != MC_CAN_ID_CMD_BASE + (node & MC_CAN_NODE_MAX)) {
		return MC_CAN_ERR_ID;
	}
	if (f->dlc != 8U) {
		return MC_CAN_ERR_DLC;
	}
	if (mc_crc8_j1850(f->data, 7U) != f->data[7]) {
		return MC_CAN_ERR_CRC;
	}
	if (f->data[0] >= (uint8_t)MC_MODE_COUNT) {
		return MC_CAN_ERR_MODE;
	}
	if (f->data[4] != 0U || f->data[5] != 0U || (f->data[1] & ~MC_CMD_FLAG_CLEAR_FAULTS)) {
		return MC_CAN_ERR_RESERVED;
	}

	const enum mc_mode mode = (enum mc_mode)f->data[0];
	const int16_t raw = (int16_t)get_u16(&f->data[2]);
	const float scale = setpoint_scale(mode);
	const float sp = (scale > 0.0f) ? (float)raw / scale : 0.0f;
	float limit;

	switch (mode) {
	case MC_MODE_SPEED:
		limit = lim->max_speed_rpm;
		break;
	case MC_MODE_CURRENT:
		limit = lim->max_current_a;
		break;
	case MC_MODE_VOLTAGE:
		limit = lim->max_duty;
		break;
	default:
		limit = INFINITY;
		break;
	}
	if (fabsf(sp) > limit) {
		return MC_CAN_ERR_RANGE;
	}

	cmd->mode = mode;
	cmd->flags = f->data[1];
	cmd->setpoint = sp;
	cmd->counter = f->data[6];
	return MC_CAN_OK;
}

void mc_can_encode_telem(uint8_t node, const struct mc_telem *t, struct mc_can_frame *f)
{
	memset(f, 0, sizeof(*f));
	f->id = MC_CAN_ID_TELEM_BASE + (node & MC_CAN_NODE_MAX);
	f->dlc = 8U;
	put_u16(&f->data[0], (uint16_t)to_i16(t->speed_rpm * MC_CAN_SPEED_SCALE));
	put_u16(&f->data[2], (uint16_t)to_i16(t->current_a * MC_CAN_CURRENT_SCALE));
	put_u16(&f->data[4], to_u16(t->vm_v * MC_CAN_VM_SCALE));
	f->data[6] = t->mode;
	f->data[7] = t->faults;
}

enum mc_can_err mc_can_decode_telem(uint8_t node, const struct mc_can_frame *f,
				    struct mc_telem *t)
{
	if (f->id != MC_CAN_ID_TELEM_BASE + (node & MC_CAN_NODE_MAX)) {
		return MC_CAN_ERR_ID;
	}
	if (f->dlc != 8U) {
		return MC_CAN_ERR_DLC;
	}
	t->speed_rpm = (float)(int16_t)get_u16(&f->data[0]) / MC_CAN_SPEED_SCALE;
	t->current_a = (float)(int16_t)get_u16(&f->data[2]) / MC_CAN_CURRENT_SCALE;
	t->vm_v = (float)get_u16(&f->data[4]) / MC_CAN_VM_SCALE;
	t->mode = f->data[6];
	t->faults = f->data[7];
	return MC_CAN_OK;
}

void mc_can_encode_heartbeat(uint8_t node, const struct mc_heartbeat *h,
			     struct mc_can_frame *f)
{
	memset(f, 0, sizeof(*f));
	f->id = MC_CAN_ID_HB_BASE + (node & MC_CAN_NODE_MAX);
	f->dlc = 8U;
	f->data[0] = h->state;
	f->data[1] = h->faults;
	put_u32(&f->data[2], h->uptime_ms);
	f->data[6] = h->cmd_count;
	f->data[7] = h->counter;
}

enum mc_can_err mc_can_decode_heartbeat(uint8_t node, const struct mc_can_frame *f,
					struct mc_heartbeat *h)
{
	if (f->id != MC_CAN_ID_HB_BASE + (node & MC_CAN_NODE_MAX)) {
		return MC_CAN_ERR_ID;
	}
	if (f->dlc != 8U) {
		return MC_CAN_ERR_DLC;
	}
	h->state = f->data[0];
	h->faults = f->data[1];
	h->uptime_ms = get_u32(&f->data[2]);
	h->cmd_count = f->data[6];
	h->counter = f->data[7];
	return MC_CAN_OK;
}
