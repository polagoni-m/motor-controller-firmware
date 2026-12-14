/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "fw_version.h"
#include "hal.h"
#include "motor.h"
#ifdef CONFIG_MOTOR_CAN
#include "can_if.h"
#endif
#ifdef CONFIG_MOTOR_UDS
#include "uds_if.h"
#endif

int main(void)
{
	int ret;

	printk("motor-controller-firmware %s on %s (%s)\n", FW_VERSION, CONFIG_BOARD_TARGET,
	       hal_name());

	ret = motor_init(NULL);
	if (ret != 0) {
		printk("motor_init failed: %d\n", ret);
		return ret;
	}
	if (motor_wait_ready(K_MSEC(500)) != 0) {
		printk("current-sense calibration timed out\n");
	} else {
		struct mc_ctrl_status s;

		motor_get_status(&s);
		printk("current-sense offset calibrated, state %s, VM %.2f V\n",
		       mc_state_name(s.state), (double)s.vm);
	}

#ifdef CONFIG_MOTOR_CAN
	ret = can_if_init(CONFIG_MOTOR_NODE_ID);
	if (ret != 0) {
		printk("CAN init failed: %d\n", ret);
	}
#endif
#ifdef CONFIG_MOTOR_UDS
	ret = uds_if_init();
	if (ret != 0) {
		printk("UDS init failed: %d\n", ret);
	}
#endif
	printk("ready: type 'motor' for commands\n");
	return 0;
}
