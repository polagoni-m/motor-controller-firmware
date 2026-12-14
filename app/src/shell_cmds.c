/*
 * Shell commands:
 *   motor status
 *   motor stop
 *   motor brake
 *   motor set speed <rpm>     (output shaft)
 *   motor set current <A>
 *   motor set duty <-0.95..0.95>   (open loop, bring-up only)
 *   motor fault clear
 *   motor can                 (CAN statistics)
 *   motor uds                 (UDS server state and statistics)
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stdlib.h>

#include <zephyr/shell/shell.h>

#include "motor.h"
#ifdef CONFIG_MOTOR_UDS
#include "uds_if.h"
#endif
#ifdef CONFIG_MOTOR_CAN
#include "can_if.h"
#endif

static const char *result_str(enum mc_cmd_result r)
{
	switch (r) {
	case MC_CMD_OK:
		return "ok";
	case MC_CMD_ERR_FAULT:
		return "refused: fault latched (motor fault clear)";
	case MC_CMD_ERR_RANGE:
		return "refused: setpoint out of range";
	case MC_CMD_ERR_STATE:
		return "refused: still calibrating";
	default:
		return "refused: bad mode";
	}
}

static int parse_float(const struct shell *sh, const char *s, float *out)
{
	char *end;
	const float v = strtof(s, &end);

	if (end == s || *end != '\0') {
		shell_error(sh, "not a number: %s", s);
		return -EINVAL;
	}
	*out = v;
	return 0;
}

static int do_set(const struct shell *sh, enum mc_mode mode, const char *arg)
{
	float v;

	if (parse_float(sh, arg, &v) != 0) {
		return -EINVAL;
	}
	const enum mc_cmd_result r = motor_command(mode, v, false);

	if (r != MC_CMD_OK) {
		shell_error(sh, "%s", result_str(r));
		return -EPERM;
	}
	shell_print(sh, "ok");
	return 0;
}

static int cmd_set_speed(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return do_set(sh, MC_MODE_SPEED, argv[1]);
}

static int cmd_set_current(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return do_set(sh, MC_MODE_CURRENT, argv[1]);
}

static int cmd_set_duty(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return do_set(sh, MC_MODE_VOLTAGE, argv[1]);
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	(void)motor_command(MC_MODE_DISABLED, 0.0f, false);
	shell_print(sh, "ok (coast)");
	return 0;
}

static int cmd_brake(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	const enum mc_cmd_result r = motor_command(MC_MODE_BRAKE, 0.0f, false);

	shell_print(sh, "%s", result_str(r));
	return (r == MC_CMD_OK) ? 0 : -EPERM;
}

static int cmd_fault_clear(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	const uint32_t left = motor_clear_faults();

	if (left != 0U) {
		shell_error(sh, "still active: 0x%02x (%s)", left, mc_fault_name(left));
		return -EBUSY;
	}
	shell_print(sh, "faults cleared");
	return 0;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct mc_ctrl_status s;
	struct motor_loop_stats ls;

	motor_get_status(&s);
	motor_get_loop_stats(&ls);
	shell_print(sh, "state    : %s", mc_state_name(s.state));
	shell_print(sh, "mode     : %s%s", mc_mode_name(s.mode), s.remote ? " (CAN)" : "");
	shell_print(sh, "setpoint : %.3f", (double)s.setpoint);
	shell_print(sh, "speed    : %.1f rpm (output)", (double)s.speed_rpm);
	shell_print(sh, "current  : ref %.3f A, est %.3f A, bus %.3f A", (double)s.i_ref,
		    (double)s.i_hat, (double)s.i_bus);
	shell_print(sh, "supply   : %.2f V, duty %.3f", (double)s.vm, (double)s.duty);
	shell_print(sh, "position : %.3f rev", (double)s.position_rev);
	shell_print(sh, "faults   : 0x%02x (%s), trips %u", s.faults, mc_fault_name(s.faults),
		    s.trip_count);
	shell_print(sh, "loop     : %u ticks, %u overruns", ls.ticks, ls.overruns);
	if (ls.valid) {
		shell_print(sh, "timing   : period %u..%u ns, exec max %u ns", ls.period_min_ns,
			    ls.period_max_ns, ls.exec_max_ns);
	}
	return 0;
}

#ifdef CONFIG_MOTOR_CAN
static int cmd_can(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct can_if_stats st;

	can_if_get_stats(&st);
	shell_print(sh, "rx ok %u, rejected %u, stale %u, refused %u; tx ok %u, err %u", st.rx_ok,
		    st.rx_rejected, st.rx_stale, st.rx_cmd_refused, st.tx_ok, st.tx_err);
	return 0;
}
#endif

#ifdef CONFIG_MOTOR_UDS
static int cmd_uds(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct uds_if_status st;

	uds_if_get_status(&st);
	shell_print(sh, "session 0x%02x, %s, slot2 state %u len %u crc 0x%08x, BS %u STmin 0x%02x",
		    st.session, st.unlocked ? "unlocked" : "locked", st.slot_state, st.img_len,
		    st.img_crc, st.bs, st.stmin);
	shell_print(sh, "req %u, pos %u, neg %u, pending %u, s3 timeouts %u, isotp err rx %u tx %u",
		    st.n_req, st.n_pos, st.n_neg, st.n_rcrrp, st.n_s3_timeouts, st.isotp_rx_err,
		    st.isotp_tx_err);
	return 0;
}
#endif

SHELL_STATIC_SUBCMD_SET_CREATE(sub_set,
	SHELL_CMD_ARG(speed, NULL, "<rpm> output-shaft speed", cmd_set_speed, 2, 0),
	SHELL_CMD_ARG(current, NULL, "<A> armature current", cmd_set_current, 2, 0),
	SHELL_CMD_ARG(duty, NULL, "<d> open-loop duty (bring-up)", cmd_set_duty, 2, 0),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_fault,
	SHELL_CMD(clear, NULL, "clear latched faults", cmd_fault_clear),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_motor,
	SHELL_CMD(status, NULL, "show controller status", cmd_status),
	SHELL_CMD(stop, NULL, "disable bridge (coast)", cmd_stop),
	SHELL_CMD(brake, NULL, "short the winding (brake)", cmd_brake),
	SHELL_CMD(set, &sub_set, "set mode and setpoint", NULL),
	SHELL_CMD(fault, &sub_fault, "fault handling", NULL),
#ifdef CONFIG_MOTOR_CAN
	SHELL_CMD(can, NULL, "CAN statistics", cmd_can),
#endif
#ifdef CONFIG_MOTOR_UDS
	SHELL_CMD(uds, NULL, "UDS server state", cmd_uds),
#endif
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(motor, &sub_motor, "motor control", NULL);
