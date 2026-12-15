/*
 * J1939 diagnostic state (DM1 / DM2 / DM3).
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>

#include "j1939/j1939_diag.h"

void j1939_diag_init(struct j1939_diag *d, const struct j1939_diag_map *map, size_t n)
{
	memset(d, 0, sizeof(*d));
	d->map = map;
	d->n = (n > J1939_DIAG_MAX) ? J1939_DIAG_MAX : n;
}

bool j1939_diag_update(struct j1939_diag *d, uint32_t fault_bits)
{
	uint32_t now = 0U;

	for (size_t i = 0; i < d->n; i++) {
		if ((fault_bits & d->map[i].bit) != 0U) {
			now |= 1U << i;
		}
	}
	const uint32_t rising = now & ~d->active;
	const uint32_t falling = d->active & ~now;

	for (size_t i = 0; i < d->n; i++) {
		if ((rising & (1U << i)) != 0U && d->oc[i] < J1939_OC_MAX) {
			d->oc[i]++;
		}
	}
	d->previous = (d->previous | falling) & ~now;
	d->active = now;
	if ((rising | falling) != 0U) {
		d->changes++;
		return true;
	}
	return false;
}

void j1939_diag_lamps(const struct j1939_diag *d, struct j1939_lamps *l)
{
	uint8_t lit = 0U;

	for (size_t i = 0; i < d->n; i++) {
		if ((d->active & (1U << i)) != 0U) {
			lit |= d->map[i].lamps;
		}
	}
	l->amber = (lit & J1939_DIAG_LAMP_AMBER) ? J1939_LAMP_ON : J1939_LAMP_OFF;
	l->red = (lit & J1939_DIAG_LAMP_RED) ? J1939_LAMP_ON : J1939_LAMP_OFF;
	l->mil = (lit & J1939_DIAG_LAMP_MIL) ? J1939_LAMP_ON : J1939_LAMP_OFF;
	l->prot = (lit & J1939_DIAG_LAMP_PROTECT) ? J1939_LAMP_ON : J1939_LAMP_OFF;
}

size_t j1939_diag_active_count(const struct j1939_diag *d)
{
	size_t n = 0U;

	for (size_t i = 0; i < d->n; i++) {
		if ((d->active & (1U << i)) != 0U) {
			n++;
		}
	}
	return n;
}

static int encode(const struct j1939_diag *d, uint32_t mask, uint8_t *buf, size_t cap)
{
	struct j1939_dtc dtcs[J1939_DIAG_MAX];
	struct j1939_lamps l;
	size_t n = 0U;

	for (size_t i = 0; i < d->n; i++) {
		if ((mask & (1U << i)) != 0U) {
			dtcs[n].spn = d->map[i].spn;
			dtcs[n].fmi = d->map[i].fmi;
			dtcs[n].oc = d->oc[i];
			n++;
		}
	}
	j1939_diag_lamps(d, &l);
	return j1939_dm_encode(&l, dtcs, n, buf, cap);
}

int j1939_diag_dm1(const struct j1939_diag *d, uint8_t *buf, size_t cap)
{
	return encode(d, d->active, buf, cap);
}

int j1939_diag_dm2(const struct j1939_diag *d, uint8_t *buf, size_t cap)
{
	return encode(d, d->previous, buf, cap);
}

void j1939_diag_clear_previous(struct j1939_diag *d)
{
	for (size_t i = 0; i < d->n; i++) {
		if ((d->previous & (1U << i)) != 0U) {
			d->oc[i] = 0U;
		}
	}
	d->previous = 0U;
}
