/*
 * Entry point of the FOC configuration (west build ... -- -DFILE_SUFFIX=foc).
 * The brushed-DC configuration (main.c) is unchanged; the CAN, UDS, J1939
 * and storage services are part of that configuration only.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "foc_hal.h"
#include "foc_motor.h"
#include "fw_version.h"

int main(void)
{
	int ret;

	printk("motor-controller-firmware %s on %s (%s), FOC\n", FW_VERSION,
	       CONFIG_BOARD_TARGET, foc_hal_name());

	ret = foc_motor_init(NULL);
	if (ret != 0) {
		printk("foc_motor_init failed: %d\n", ret);
		return ret;
	}
	if (foc_motor_wait_ready(K_MSEC(500)) != 0) {
		printk("current-sense calibration timed out\n");
	} else {
		struct foc_status s;
		struct foc_cfg cfg;

		foc_motor_get_status(&s);
		foc_motor_get_cfg(&cfg);
		printk("FOC: current-sense offsets calibrated, state %s, VDC %.2f V\n",
		       foc_state_name(s.state), (double)s.vdc);
		printk("FOC: current loop %u us, speed loop every %u, %.0f pole pairs\n",
		       CONFIG_MOTOR_FOC_PERIOD_US, cfg.speed_div, (double)cfg.motor.pp);
	}
	printk("ready: type 'foc' for commands\n");
	return 0;
}
