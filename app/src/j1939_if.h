/*
 * SAE J1939 node of the motor controller (29-bit identifiers on the same
 * CAN controller as the 11-bit command/telemetry set and UDS):
 *
 *   - address claim at start-up (NAME below), answer to requests for it
 *   - DM1 (active DTCs from the fault manager) every second and on change
 *   - responses to requests (PGN 59904) for DM1, DM2, software and
 *     component identification and the motor status; DM3 / DM11 clear;
 *     NACK for unsupported PGNs requested destination-specifically
 *   - messages over 8 bytes with the transport protocol: BAM for global
 *     destinations, RTS/CTS to a requester
 *   - motor status in a proprietary-B PGN (65296) every 100 ms
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_J1939_IF_H_
#define APP_J1939_IF_H_

#include <stdbool.h>
#include <stdint.h>

#include "j1939/j1939.h"

struct j1939_if_stats {
	uint8_t sa;
	bool claimed;
	bool lost_address;
	uint32_t tx_ok;
	uint32_t tx_err;
	uint32_t rx;
	uint32_t requests;
	uint32_t nacks;
	uint32_t acks;
	uint32_t dm1_sent;
	uint32_t dm1_changes;
	uint32_t active_dtcs;
	uint32_t status_sent;
	uint32_t tp_busy;     /**< multi-packet message dropped: sender busy */
	uint32_t rts_refused; /**< incoming RTS answered with Abort */
	struct j1939_tp_stats bam;
	struct j1939_tp_stats cmdt;
	/* Timing on the firmware's own clock [us], taken when a send returned
	 * (for BAM packets: when the frame had left the controller). Lets a
	 * test judge timing without mapping host time to firmware time.
	 */
	uint32_t status_periods; /**< motor status periods measured */
	uint32_t status_period_min_us;
	uint32_t status_period_max_us;
	uint32_t bam_gaps; /**< gaps between frames of one BAM */
	uint32_t bam_gap_min_us;
	uint32_t bam_gap_max_us;
	uint32_t t3_aborts;  /**< RTS -> Abort (timeout) measured */
	uint32_t t3_last_us; /**< last RTS -> Abort (timeout) */
};

/** Install the receive filters and start the J1939 thread. */
int j1939_if_init(void);

void j1939_if_get_stats(struct j1939_if_stats *st);

/* Fault bit -> DTC mapping (also documented in docs/j1939.md). */
#define J1939_SPN_MC_OVERCURRENT 520192U /* proprietary SPN range */
#define J1939_SPN_MC_STALL 520193U
#define J1939_SPN_BATTERY_POTENTIAL 168U /* supply voltage */
#define J1939_SPN_MC_CMD_TIMEOUT 520194U
#define J1939_SPN_MC_CURRENT_SENSE 520195U

/* Motor status (PGN 65296, proprietary B) scaling */
#define J1939_MCS_SPEED_RES 0.125f   /* rpm / bit */
#define J1939_MCS_SPEED_OFS -4000.0f /* rpm */
#define J1939_MCS_CURRENT_RES 0.001f /* A / bit */
#define J1939_MCS_CURRENT_OFS -32.0f /* A */
#define J1939_MCS_VM_RES 0.05f       /* V / bit (as SPN 168) */

#endif /* APP_J1939_IF_H_ */
