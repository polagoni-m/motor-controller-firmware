/*
 * J1939 diagnostic state for a set of fault bits: which DTCs are active
 * (DM1) or previously active (DM2), their occurrence counts and the lamp
 * status. Portable; the application maps its fault bits to SPN / FMI /
 * lamp with a table and calls j1939_diag_update() with the latched bits.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef J1939_J1939_DIAG_H_
#define J1939_J1939_DIAG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "j1939/j1939.h"

#ifdef __cplusplus
extern "C" {
#endif

#define J1939_DIAG_MAX 8U

enum j1939_diag_lamp {
	J1939_DIAG_LAMP_NONE = 0,
	J1939_DIAG_LAMP_AMBER = 1U << 0,
	J1939_DIAG_LAMP_RED = 1U << 1,
	J1939_DIAG_LAMP_MIL = 1U << 2,
	J1939_DIAG_LAMP_PROTECT = 1U << 3,
};

struct j1939_diag_map {
	uint32_t bit;  /**< application fault bit */
	uint32_t spn;
	uint8_t fmi;
	uint8_t lamps; /**< enum j1939_diag_lamp bits lit while active */
};

struct j1939_diag {
	const struct j1939_diag_map *map;
	size_t n;
	uint32_t active;   /**< mask over map entries (bit i = map[i]) */
	uint32_t previous; /**< entries that were active and are no longer */
	uint8_t oc[J1939_DIAG_MAX];
	uint32_t changes;  /**< number of updates that changed the active set */
};

/** @p n must be at most J1939_DIAG_MAX. */
void j1939_diag_init(struct j1939_diag *d, const struct j1939_diag_map *map, size_t n);

/** Apply the application's latched fault bits. A map entry that becomes
 *  active increments its occurrence count (saturating at 126); one that
 *  becomes inactive moves to the previously-active list.
 *  @return true if the set of active DTCs changed
 */
bool j1939_diag_update(struct j1939_diag *d, uint32_t fault_bits);

/** Lamp status from the active DTCs. */
void j1939_diag_lamps(const struct j1939_diag *d, struct j1939_lamps *l);

/** Number of active DTCs. */
size_t j1939_diag_active_count(const struct j1939_diag *d);

/** Encode DM1 (active) / DM2 (previously active); see j1939_dm_encode(). */
int j1939_diag_dm1(const struct j1939_diag *d, uint8_t *buf, size_t cap);
int j1939_diag_dm2(const struct j1939_diag *d, uint8_t *buf, size_t cap);

/** DM3: forget previously active DTCs (and their occurrence counts). */
void j1939_diag_clear_previous(struct j1939_diag *d);

#ifdef __cplusplus
}
#endif

#endif /* J1939_J1939_DIAG_H_ */
