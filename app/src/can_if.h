/*
 * CAN interface: command reception and telemetry/heartbeat transmission
 * over the devicetree's zephyr,canbus controller (FDCAN1 on the NUCLEO,
 * the loopback driver on native_sim).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_CAN_IF_H_
#define APP_CAN_IF_H_

#include <stdint.h>

struct can_if_stats {
	uint32_t rx_ok;
	uint32_t rx_rejected;    /**< failed decode (CRC, range, ...) */
	uint32_t rx_stale;       /**< repeated rolling counter */
	uint32_t rx_cmd_refused; /**< valid frame but controller refused (fault) */
	uint32_t tx_ok;
	uint32_t tx_err;
};

/** Configure the controller (500 kbit/s), install the command filter and
 *  start the RX and telemetry threads.
 */
int can_if_init(uint8_t node_id);

void can_if_get_stats(struct can_if_stats *st);

#endif /* APP_CAN_IF_H_ */
