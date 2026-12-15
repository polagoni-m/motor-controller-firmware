/*
 * Bluetooth LE peripheral: Motor Service (telemetry notifications,
 * parameters, control point, throughput test stream), Device Information
 * Service, advertising and LE Secure Connections pairing.
 *
 * Security (docs/ble.md): reads and notifications are open; every write
 * that changes behaviour (parameters, control point) needs an encrypted,
 * authenticated LE Secure Connections link, i.e. Security Mode 1 Level 4,
 * reached by passkey entry with the passkey CONFIG_MOTOR_BLE_PASSKEY.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_BLE_SVC_H_
#define APP_BLE_SVC_H_

#include <stdint.h>

struct ble_svc_stats {
	uint32_t connections;
	uint32_t disconnections;
	uint32_t telem_sent;      /**< telemetry notifications queued */
	uint32_t telem_dropped;   /**< samples not queued: ATT buffers in use */
	uint32_t stream_pdus;
	uint32_t param_writes;    /**< accepted and saved */
	uint32_t param_rejects;   /**< range or length */
	uint32_t ctl_writes;
	uint32_t ctl_rejects;
};

/** Enable the controller and host. Call before storage_init(): the
 *  settings load that follows also restores the bonds.
 */
int ble_svc_enable(void);

/** Start the telemetry and stream threads and advertising. */
int ble_svc_start(void);

void ble_svc_get_stats(struct ble_svc_stats *st);

#endif /* APP_BLE_SVC_H_ */
