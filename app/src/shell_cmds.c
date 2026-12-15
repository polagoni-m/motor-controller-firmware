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
 *   motor j1939               (J1939 address, DM1 and transport statistics)
 *   motor log [n]             (last n stored events, default 20)
 *   motor log clear
 *   motor storage             (event log and parameter store status)
 *   motor param show
 *   motor param set <node|imax|bw|b> <value>   (stored, applied at reset)
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stdlib.h>
#include <string.h>

#include <zephyr/shell/shell.h>

#include "motor.h"
#ifdef CONFIG_MOTOR_UDS
#include "uds_if.h"
#endif
#ifdef CONFIG_MOTOR_CAN
#include "can_if.h"
#endif
#ifdef CONFIG_MOTOR_J1939
#include "j1939_if.h"
#endif
#ifdef CONFIG_MOTOR_STORAGE
#include "storage.h"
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

#ifdef CONFIG_MOTOR_J1939
static int cmd_j1939(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct j1939_if_stats st;

	j1939_if_get_stats(&st);
	shell_print(sh, "j1939 sa=0x%02x claimed=%u lost=%u active_dtcs=%u dm1_sent=%u dm1_changes=%u status_sent=%u",
		    st.sa, st.claimed, st.lost_address, st.active_dtcs, st.dm1_sent, st.dm1_changes,
		    st.status_sent);
	shell_print(sh, "j1939 rx=%u tx_ok=%u tx_err=%u requests=%u acks=%u nacks=%u tp_busy=%u rts_refused=%u",
		    st.rx, st.tx_ok, st.tx_err, st.requests, st.acks, st.nacks, st.tp_busy,
		    st.rts_refused);
	shell_print(sh, "j1939 bam sessions=%u completed=%u packets=%u", st.bam.sessions,
		    st.bam.completed, st.bam.packets);
	shell_print(sh, "j1939 cmdt sessions=%u completed=%u packets=%u retransmits=%u aborted_rx=%u timeouts=%u",
		    st.cmdt.sessions, st.cmdt.completed, st.cmdt.packets, st.cmdt.retransmits,
		    st.cmdt.aborted_rx, st.cmdt.timeouts);
	shell_print(sh, "j1939 timing status_periods=%u status_period_min_us=%u status_period_max_us=%u",
		    st.status_periods, st.status_period_min_us, st.status_period_max_us);
	shell_print(sh, "j1939 timing bam_gaps=%u bam_gap_min_us=%u bam_gap_max_us=%u t3_aborts=%u t3_last_us=%u",
		    st.bam_gaps, st.bam_gap_min_us, st.bam_gap_max_us, st.t3_aborts,
		    st.t3_last_us);
	return 0;
}
#endif

#ifdef CONFIG_MOTOR_STORAGE
struct log_print_ctx {
	const struct shell *sh;
	uint32_t skip;
};

static int log_print_cb(const struct evlog_record *rec, void *arg)
{
	struct log_print_ctx *c = arg;
	struct storage_evt e;

	if (c->skip > 0U) {
		c->skip--;
		return 0;
	}
	if (rec->len != STORAGE_EVT_SIZE) {
		shell_print(c->sh, "#%u type %u len %u", rec->seq, rec->type, rec->len);
		return 0;
	}
	storage_evt_decode(rec->data, &e);
	shell_print(c->sh, "#%-5u %9u ms  %-14s faults 0x%02x  %6.1f rpm  %6d mA  %5u mV  %s",
		    rec->seq, e.uptime_ms, storage_evt_name(rec->type), e.faults,
		    (double)e.speed_drpm / 10.0, e.current_ma, e.vm_mv,
		    mc_mode_name((enum mc_mode)e.mode));
	return 0;
}

static int cmd_log(const struct shell *sh, size_t argc, char **argv)
{
	uint32_t n = 20U;
	const int total = storage_log_walk(NULL, NULL);

	if (argc > 1) {
		n = (uint32_t)strtoul(argv[1], NULL, 10);
	}
	if (total < 0) {
		shell_error(sh, "event log unavailable: %d", total);
		return total;
	}
	struct log_print_ctx c = {
		.sh = sh,
		.skip = (uint32_t)total > n ? (uint32_t)total - n : 0U,
	};

	(void)storage_log_walk(log_print_cb, &c);
	shell_print(sh, "%d events stored", total);
	return 0;
}

static int cmd_log_clear(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	const int ret = storage_log_clear();

	/* shell_print() appends the newline by string-literal concatenation,
	 * so the format must be a literal, not a conditional expression
	 */
	if (ret == 0) {
		shell_print(sh, "event log cleared");
	} else {
		shell_error(sh, "clear failed: %d", ret);
	}
	return ret;
}

static int cmd_storage(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct storage_info i;

	storage_get_info(&i);
	shell_print(sh, "params   : %s (%s)", i.params_from_flash ? "from flash" : "defaults",
		    storage_params_src_name(i.params_src));
	if (i.settings_err != 0) {
		shell_print(sh, "params store unavailable (settings error %d)", i.settings_err);
	}
	if (!i.log_ok) {
		shell_print(sh, "event log: not mounted");
		return 0;
	}
	shell_print(sh, "event log: %u records, %u sectors x %u B, erase count %u..%u",
		    i.records, i.sectors, i.sector_size, i.erase_min, i.erase_max);
	shell_print(sh, "since boot: %u appended (%u B payload, %u B programmed), %u erases",
		    i.stats.records, i.stats.payload_bytes, i.stats.prog_bytes, i.stats.erases);
	shell_print(sh, "recovery : %u torn records, %u corrupt sectors, %u sectors closed",
		    i.stats.torn_records, i.stats.corrupt_sectors, i.stats.sectors_closed);
	return 0;
}

static int cmd_param_show(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	struct motor_params p;

	storage_params_get(&p);
	shell_print(sh, "node  %u", p.node_id);
	shell_print(sh, "imax  %.3f A", (double)p.i_max);
	shell_print(sh, "bw    %.2f Hz (speed loop)", (double)p.speed_bw_hz);
	shell_print(sh, "b     %.2f (setpoint weight)", (double)p.speed_sp_weight);
	return 0;
}

static int cmd_param_set(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	struct motor_params p;
	float v;

	if (parse_float(sh, argv[2], &v) != 0) {
		return -EINVAL;
	}
	storage_params_get(&p);
	if (strcmp(argv[1], "node") == 0) {
		p.node_id = (v >= 1.0f && v <= 127.0f) ? (uint8_t)v : 0U;
	} else if (strcmp(argv[1], "imax") == 0) {
		p.i_max = v;
	} else if (strcmp(argv[1], "bw") == 0) {
		p.speed_bw_hz = v;
	} else if (strcmp(argv[1], "b") == 0) {
		p.speed_sp_weight = v;
	} else {
		shell_error(sh, "unknown parameter %s (node, imax, bw, b)", argv[1]);
		return -EINVAL;
	}
	const int ret = storage_params_save(&p);

	if (ret != 0) {
		shell_error(sh, "not saved: %s", ret == -EINVAL ? "out of range" : "flash error");
		return ret;
	}
	shell_print(sh, "saved; applied at the next reset");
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

#ifdef CONFIG_MOTOR_STORAGE
SHELL_STATIC_SUBCMD_SET_CREATE(sub_log,
	SHELL_CMD(clear, NULL, "erase the event log", cmd_log_clear),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(sub_param,
	SHELL_CMD(show, NULL, "show parameters", cmd_param_show),
	SHELL_CMD_ARG(set, NULL, "<node|imax|bw|b> <value> store a parameter", cmd_param_set,
		      3, 0),
	SHELL_SUBCMD_SET_END);
#endif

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
#ifdef CONFIG_MOTOR_J1939
	SHELL_CMD(j1939, NULL, "J1939 statistics", cmd_j1939),
#endif
#ifdef CONFIG_MOTOR_STORAGE
	SHELL_CMD_ARG(log, &sub_log, "[n] show the last n stored events", cmd_log, 1, 1),
	SHELL_CMD(storage, NULL, "event log / parameter store status", cmd_storage),
	SHELL_CMD(param, &sub_param, "persistent parameters", NULL),
#endif
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(motor, &sub_motor, "motor control", NULL);
