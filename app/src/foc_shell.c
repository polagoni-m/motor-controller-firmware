/*
 * Shell commands of the FOC configuration: foc <subcommand>.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <stdlib.h>
#include <string.h>

#include <zephyr/shell/shell.h>

#include "foc_motor.h"

static const char *const result_names[] = {"ok", "faults latched", "out of range",
					   "wrong state"};

static int report(const struct shell *sh, enum foc_cmd_result r)
{
	const int idx = -(int)r;

	if (r != FOC_CMD_OK) {
		shell_error(sh, "rejected: %s", (idx >= 0 && idx < 4) ? result_names[idx] : "?");
		return -EINVAL;
	}
	return 0;
}

static int cmd_speed(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return report(sh, foc_motor_command(FOC_MODE_SPEED, strtof(argv[1], NULL), 0.0f));
}

static int cmd_current(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return report(sh, foc_motor_command(FOC_MODE_CURRENT, strtof(argv[1], NULL),
					    strtof(argv[2], NULL)));
}

static int cmd_voltage(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	return report(sh, foc_motor_command(FOC_MODE_VOLTAGE, strtof(argv[1], NULL),
					    strtof(argv[2], NULL)));
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	return report(sh, foc_motor_command(FOC_MODE_DISABLED, 0.0f, 0.0f));
}

static int cmd_clear(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "faults left: 0x%02x", foc_motor_clear_faults());
	return 0;
}

static int cmd_source(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	enum foc_angle_src src;

	if (strcmp(argv[1], "encoder") == 0) {
		src = FOC_SRC_ENCODER;
	} else if (strcmp(argv[1], "hybrid") == 0) {
		src = FOC_SRC_HYBRID;
	} else if (strcmp(argv[1], "sensorless") == 0) {
		src = FOC_SRC_SENSORLESS;
	} else {
		shell_error(sh, "encoder | hybrid | sensorless");
		return -EINVAL;
	}
	if (foc_motor_set_source(src) != 0) {
		shell_error(sh, "stop the motor first");
		return -EBUSY;
	}
	return 0;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	static const char *const src_names[] = {"encoder", "hybrid", "sensorless"};
	struct foc_status s;
	struct foc_loop_stats ls;

	foc_motor_get_status(&s);
	foc_motor_get_loop_stats(&ls);
	shell_print(sh, "state %s, mode %d, source %s, angle from %s, faults 0x%02x, warnings 0x%02x",
		    foc_state_name(s.state), (int)s.mode, src_names[s.src], foc_used_name(s.used),
		    s.faults, s.warnings);
	shell_print(sh, "speed %.0f rpm (ref %.0f; encoder %.0f, observer %.0f, locked %d)",
		    (double)s.rpm, (double)s.rpm_ref, (double)s.rpm_enc, (double)s.rpm_obs,
		    s.obs_locked);
	shell_print(sh, "id %.2f / %.2f A, iq %.2f / %.2f A, vd %.2f V, vq %.2f V, m %.3f, VDC %.2f V",
		    (double)s.id, (double)s.id_ref, (double)s.iq, (double)s.iq_ref, (double)s.vd,
		    (double)s.vq, (double)s.m, (double)s.vdc);
	shell_print(sh, "observer - encoder angle %.2f deg, encoder calibrated %d",
		    (double)(s.obs_err_enc * 57.2957795f), s.enc_calibrated);
	shell_print(sh, "ticks %u, overruns %u, voltage-limited %u, outside hexagon %u", s.ticks,
		    ls.overruns, s.vlim_count, s.ovm_count);
	if (ls.valid) {
		shell_print(sh, "max loop execution %u ns", ls.exec_max_ns);
	}
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	foc_cmds,
	SHELL_CMD_ARG(speed, NULL, "speed <rpm>  mechanical speed", cmd_speed, 2, 0),
	SHELL_CMD_ARG(current, NULL, "current <id A> <iq A>", cmd_current, 3, 0),
	SHELL_CMD_ARG(voltage, NULL, "voltage <vd V> <vq V>  open loop (bring-up)", cmd_voltage, 3,
		      0),
	SHELL_CMD_ARG(stop, NULL, "all switches off", cmd_stop, 1, 0),
	SHELL_CMD_ARG(clear, NULL, "clear latched faults", cmd_clear, 1, 0),
	SHELL_CMD_ARG(source, NULL, "source encoder|hybrid|sensorless", cmd_source, 2, 0),
	SHELL_CMD_ARG(status, NULL, "state, speeds, currents, angles", cmd_status, 1, 0),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(foc, &foc_cmds, "Field-oriented control (PMSM)", NULL);
