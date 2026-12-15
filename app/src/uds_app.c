/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#ifdef CONFIG_REBOOT
#include <zephyr/sys/reboot.h>
#endif
#ifdef CONFIG_ARCH_POSIX
#include <cmdline.h>
#include <posix_native_task.h>
#endif

#include "fw_version.h"
#include "motor.h"
#include "uds_app.h"

LOG_MODULE_REGISTER(uds_app, LOG_LEVEL_INF);

#define CAL_I_MAX_MIN_MA 200U
#define CAL_I_MAX_MAX_MA 1500U

static atomic_t inhibit;

/* Values from the native_sim command line; the parser presets them to
 * NULL / UINT32_MAX, which means "not given".
 */
static struct {
	const char *serial;
	uint32_t bs;
	uint32_t stmin;
} opt = {
	.serial = NULL,
	.bs = UINT32_MAX,
	.stmin = UINT32_MAX,
};

#ifdef CONFIG_ARCH_POSIX
/* native_sim command-line options, so a test station can give each
 * simulated unit its serial number and choose the ISO-TP flow control.
 */
static void uds_add_options(void)
{
	static struct args_struct_t options[] = {
		{.option = "uds_serial", .name = "str", .type = 's', .dest = (void *)&opt.serial,
		 .descript = "ECU serial number reported in DID 0xF18C"},
		{.option = "uds_bs", .name = "n", .type = 'u', .dest = &opt.bs,
		 .descript = "ISO-TP block size the UDS server advertises (0 = no limit)"},
		{.option = "uds_stmin", .name = "n", .type = 'u', .dest = &opt.stmin,
		 .descript = "ISO-TP STmin byte the UDS server advertises (0-127 ms, 0xF1-0xF9)"},
		ARG_TABLE_ENDMARKER,
	};

	native_add_command_line_opts(options);
}

NATIVE_TASK(uds_add_options, PRE_BOOT_1, 21);
#endif

static const char *serial_number(void)
{
	return (opt.serial != NULL && opt.serial[0] != '\0') ? opt.serial : CONFIG_MOTOR_UDS_SERIAL;
}

const char *uds_app_serial(void)
{
	return serial_number();
}

void uds_app_fc_opts(uint8_t *bs, uint8_t *stmin)
{
	*bs = (opt.bs <= 255U) ? (uint8_t)opt.bs : (uint8_t)CONFIG_MOTOR_UDS_ISOTP_BS;
	/* reserved STmin values (0x80-0xF0, 0xFA-0xFF) fall back to the default */
	const bool valid = opt.stmin <= 0x7FU || (opt.stmin >= 0xF1U && opt.stmin <= 0xF9U);

	*stmin = valid ? (uint8_t)opt.stmin : (uint8_t)CONFIG_MOTOR_UDS_ISOTP_STMIN;
}

bool uds_app_motion_inhibited(void)
{
	return atomic_get(&inhibit) != 0;
}

static void put_be16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)v;
}

static int16_t sat_i16(float x)
{
	const float r = roundf(x);

	if (r != r) {
		return 0;
	}
	return (r > 32767.0f) ? INT16_MAX : (r < -32768.0f) ? INT16_MIN : (int16_t)r;
}

static uint16_t sat_u16(float x)
{
	const float r = roundf(x);

	return (r != r || r <= 0.0f) ? 0U : (r > 65535.0f) ? UINT16_MAX : (uint16_t)r;
}

static int put_str(const char *str, uint8_t *buf, size_t max)
{
	const size_t n = strlen(str);

	if (n > max) {
		return -(int)UDS_NRC_RTL;
	}
	memcpy(buf, str, n);
	return (int)n;
}

static int read_did(void *ctx, uint16_t did, uint8_t *buf, size_t max)
{
	ARG_UNUSED(ctx);
	struct mc_ctrl_status s;

	if (did == UDS_DID_SERIAL) {
		return put_str(serial_number(), buf, max);
	}
	if (did == UDS_DID_SW_VERSION) {
		return put_str(FW_VERSION, buf, max);
	}
	if (did == UDS_DID_CAL_I_MAX) {
		struct mc_ctrl_cfg cfg;

		if (max < 2U) {
			return -(int)UDS_NRC_RTL;
		}
		motor_get_cfg(&cfg);
		put_be16(buf, sat_u16(cfg.i_max * 1000.0f));
		return 2;
	}

	motor_get_status(&s);
	switch (did) {
	case UDS_DID_MOTOR_SPEED:
		if (max < 2U) {
			return -(int)UDS_NRC_RTL;
		}
		put_be16(buf, (uint16_t)sat_i16(s.speed_rpm * 10.0f));
		return 2;
	case UDS_DID_BUS_VOLTAGE:
		if (max < 2U) {
			return -(int)UDS_NRC_RTL;
		}
		put_be16(buf, sat_u16(s.vm * 1000.0f));
		return 2;
	case UDS_DID_BUS_CURRENT:
		if (max < 2U) {
			return -(int)UDS_NRC_RTL;
		}
		put_be16(buf, (uint16_t)sat_i16(s.i_bus * 1000.0f));
		return 2;
	case UDS_DID_FAULT_FLAGS:
		if (max < 3U) {
			return -(int)UDS_NRC_RTL;
		}
		buf[0] = (uint8_t)s.faults;
		put_be16(&buf[1], (uint16_t)MIN(s.trip_count, 0xFFFFU));
		return 3;
	default:
		return -(int)UDS_NRC_ROOR;
	}
}

static int write_did(void *ctx, uint16_t did, const uint8_t *data, size_t len)
{
	ARG_UNUSED(ctx);
	if (did != UDS_DID_CAL_I_MAX || len != 2U) {
		return UDS_NRC_ROOR;
	}
	const uint16_t ma = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);

	if (ma < CAL_I_MAX_MIN_MA || ma > CAL_I_MAX_MAX_MA) {
		return UDS_NRC_ROOR;
	}
	struct mc_ctrl_cfg cfg;

	motor_get_cfg(&cfg);
	cfg.i_max = (float)ma / 1000.0f;
	cfg.limits.max_current_a = cfg.i_max;
	/* RAM only: the value returns to the default after a reset */
	motor_reconfigure(&cfg);
	LOG_INF("calibration: speed-loop current limit %u mA", ma);
	return 0;
}

static bool app_idle(void *ctx)
{
	ARG_UNUSED(ctx);
	struct mc_ctrl_status s;

	motor_get_status(&s);
	return (s.mode == MC_MODE_DISABLED || s.mode == MC_MODE_BRAKE) &&
	       fabsf(s.speed_rpm) < 5.0f;
}

/* Self-test result record: [0] failed-check bits (0 = pass),
 * [1..2] VM [mV], [3] latched faults.
 *   bit0 VM outside 10.0-14.0 V, bit1 latched fault, bit2 current-sense
 *   offset not calibrated, bit3 shaft turning while disabled
 */
static int self_test(void *ctx, uint8_t *res, size_t max)
{
	ARG_UNUSED(ctx);
	struct mc_ctrl_status s;
	uint8_t failed = 0U;

	if (max < 4U) {
		return -1;
	}
	motor_get_status(&s);
	if (s.vm < 10.0f || s.vm > 14.0f) {
		failed |= 0x01U;
	}
	if (s.faults != 0U) {
		failed |= 0x02U;
	}
	if (s.state == MC_STATE_INIT) {
		failed |= 0x04U;
	}
	if (fabsf(s.speed_rpm) >= 5.0f) {
		failed |= 0x08U;
	}
	res[0] = failed;
	put_be16(&res[1], sat_u16(s.vm * 1000.0f));
	res[3] = (uint8_t)s.faults;
	return 4;
}

static void session_changed(void *ctx, enum uds_session ses)
{
	ARG_UNUSED(ctx);
	if (ses == UDS_SESSION_PROGRAMMING) {
		atomic_set(&inhibit, 1);
		(void)motor_command(MC_MODE_DISABLED, 0.0f, false);
	} else {
		atomic_set(&inhibit, 0);
	}
	LOG_INF("diagnostic session 0x%02x", (unsigned int)ses);
}

void uds_app_fill_ops(struct uds_ops *ops)
{
	ops->read_did = read_did;
	ops->write_did = write_did;
	ops->idle = app_idle;
	ops->self_test = self_test;
	ops->session_changed = session_changed;
}

void uds_app_reset(enum uds_reset_type type)
{
	LOG_INF("ECU reset 0x%02x", (unsigned int)type);
#ifdef CONFIG_REBOOT
	sys_reboot(type == UDS_RESET_HARD ? SYS_REBOOT_COLD : SYS_REBOOT_WARM);
#else
	/* No reboot support (native_sim test builds): reset the application
	 * state in place instead: motor disabled, faults cleared, default
	 * calibration, motion allowed again. The UDS server re-initialises
	 * itself after this returns.
	 */
	struct mc_ctrl_cfg cfg;

	(void)motor_command(MC_MODE_DISABLED, 0.0f, false);
	mc_ctrl_default_cfg(&cfg);
	motor_reconfigure(&cfg);
	(void)motor_clear_faults();
	atomic_set(&inhibit, 0);
#endif
}
