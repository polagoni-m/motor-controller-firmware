/*
 * Stub application for the ISO-TP tests (replaces app/src/uds_app.c).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef UDS_STUB_H_
#define UDS_STUB_H_

#include <stdint.h>

#include "uds_app.h"

#define UDS_STUB_BS 4U
#define UDS_STUB_STMIN 1U
#define UDS_STUB_SERIAL "TESTSN-01"

void uds_stub_reset_counters(void);
int uds_stub_last_session(void);
uint32_t uds_stub_resets(void);

#endif /* UDS_STUB_H_ */
