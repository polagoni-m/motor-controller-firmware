/*
 * Application side of the UDS server: data identifiers, the calibration
 * parameter, the self-test routine, session effects and ECU reset.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_UDS_APP_H_
#define APP_UDS_APP_H_

#include <stdbool.h>
#include <stdint.h>

#include "uds/uds_server.h"

/** Fill the application hooks of ops (read/write DID, idle, self-test,
 *  session_changed). */
void uds_app_fill_ops(struct uds_ops *ops);

/** ISO-TP flow-control parameters the server advertises when it receives
 *  a segmented request (block size, raw STmin byte). */
void uds_app_fc_opts(uint8_t *bs, uint8_t *stmin);

/** Perform an ECU reset requested with 0x11 (after its response was sent). */
void uds_app_reset(enum uds_reset_type type);

/** ECU serial number (DID 0xF18C; also the J1939 component identification). */
const char *uds_app_serial(void);

/** True while motion commands must be refused (programming session). */
bool uds_app_motion_inhibited(void);

#endif /* APP_UDS_APP_H_ */
