/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>

#include <zephyr/kernel.h>

#include "uds_stub.h"

static int last_session;
static uint32_t resets;

static int read_did(void *ctx, uint16_t did, uint8_t *buf, size_t max)
{
	ARG_UNUSED(ctx);
	const char *s = NULL;

	switch (did) {
	case UDS_DID_SERIAL:
		s = UDS_STUB_SERIAL;
		break;
	case UDS_DID_SW_VERSION:
		s = "0.1.0";
		break;
	case UDS_DID_MOTOR_SPEED:
		if (max < 2U) {
			return -(int)UDS_NRC_RTL;
		}
		buf[0] = 0x04;
		buf[1] = 0xB0;
		return 2;
	default:
		return -(int)UDS_NRC_ROOR;
	}
	if (strlen(s) > max) {
		return -(int)UDS_NRC_RTL;
	}
	memcpy(buf, s, strlen(s));
	return (int)strlen(s);
}

static bool idle(void *ctx)
{
	ARG_UNUSED(ctx);
	return true;
}

static void session_changed(void *ctx, enum uds_session s)
{
	ARG_UNUSED(ctx);
	last_session = (int)s;
}

void uds_app_fill_ops(struct uds_ops *ops)
{
	ops->read_did = read_did;
	ops->idle = idle;
	ops->session_changed = session_changed;
}

void uds_app_fc_opts(uint8_t *bs, uint8_t *stmin)
{
	*bs = UDS_STUB_BS;
	*stmin = UDS_STUB_STMIN;
}

void uds_app_reset(enum uds_reset_type type)
{
	ARG_UNUSED(type);
	resets++;
}

bool uds_app_motion_inhibited(void)
{
	return false;
}

void uds_stub_reset_counters(void)
{
	resets = 0U;
}

int uds_stub_last_session(void)
{
	return last_session;
}

uint32_t uds_stub_resets(void)
{
	return resets;
}
