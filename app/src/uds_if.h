/*
 * UDS server transport: ISO-TP (Zephyr's ISO 15765-2 subsystem) on the
 * zephyr,canbus controller, physical addressing, normal 11-bit IDs.
 *
 *   tester -> server  CONFIG_MOTOR_UDS_RX_ID (default 0x7E0)
 *   server -> tester  CONFIG_MOTOR_UDS_TX_ID (default 0x7E8)
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_UDS_IF_H_
#define APP_UDS_IF_H_

#include <stdbool.h>
#include <stdint.h>

struct uds_if_status {
	uint8_t session;
	bool unlocked;
	uint8_t slot_state;
	uint32_t img_len;
	uint32_t img_crc;
	uint8_t bs;
	uint8_t stmin;
	uint32_t n_req;
	uint32_t n_pos;
	uint32_t n_neg;
	uint32_t n_rcrrp;
	uint32_t n_s3_timeouts;
	uint32_t isotp_rx_err;
	uint32_t isotp_tx_err;
};

/** Open slot 2, bind ISO-TP and start the server thread. */
int uds_if_init(void);

void uds_if_get_status(struct uds_if_status *st);

#endif /* APP_UDS_IF_H_ */
