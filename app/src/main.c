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
#ifdef CONFIG_MOTOR_J1939
#include "j1939_if.h"
#endif
#ifdef CONFIG_MOTOR_STORAGE
#include "storage.h"
#endif
#ifdef CONFIG_MOTOR_BLE
#include "ble_svc.h"
#endif

int main(void)
{
	int ret;

	printk("motor-controller-firmware %s on %s (%s)\n", FW_VERSION, CONFIG_BOARD_TARGET,
	       hal_name());

	uint8_t node_id = CONFIG_MOTOR_NODE_ID;
	struct mc_ctrl_cfg cfg;

	mc_ctrl_default_cfg(&cfg);
#ifdef CONFIG_MOTOR_BLE
	/* before storage_init(): its settings load also restores the bonds */
	ret = ble_svc_enable();
	if (ret != 0) {
		printk("BLE init failed: %d\n", ret);
	}
#endif
#ifdef CONFIG_MOTOR_STORAGE
	{
		struct motor_params mp;
		struct storage_info si;

		(void)storage_init();
		storage_params_get(&mp);
		storage_params_apply(&mp, &cfg);
		node_id = mp.node_id;
		storage_get_info(&si);
		printk("storage: params %s, event log %u records in %u x %u B sectors\n",
		       si.params_from_flash ? "loaded" : "defaults", si.records, si.sectors,
		       si.sector_size);
#ifdef CONFIG_MOTOR_BLE
		printk("params: node %u, i_max %u mA, speed bw %u x 0.01 Hz, b %u x 0.001\n",
		       mp.node_id, (unsigned int)(mp.i_max * 1000.0f + 0.5f),
		       (unsigned int)(mp.speed_bw_hz * 100.0f + 0.5f),
		       (unsigned int)(mp.speed_sp_weight * 1000.0f + 0.5f));
#endif
	}
#endif

	ret = motor_init(&cfg);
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

#ifdef CONFIG_MOTOR_STORAGE
	storage_monitor_start();
#endif
#ifdef CONFIG_MOTOR_CAN
	ret = can_if_init(node_id);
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
#ifdef CONFIG_MOTOR_J1939
	ret = j1939_if_init();
	if (ret != 0) {
		printk("J1939 init failed: %d\n", ret);
	}
#endif
#ifdef CONFIG_MOTOR_BLE
	(void)ble_svc_start();
#endif
#ifdef CONFIG_SHELL
	printk("ready: type 'motor' for commands\n");
#else
	printk("ready\n");
#endif
	return 0;
}
