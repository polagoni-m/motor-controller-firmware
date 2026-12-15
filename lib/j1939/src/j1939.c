/*
 * SAE J1939: identifier, DTC / DM1 packing, NAME, transport sender.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>

#include "j1939/j1939.h"

#define TP_PRIO 7U

/* ------------------------------------------------------------ identifier */
uint32_t j1939_id_encode(const struct j1939_id *id)
{
	uint32_t pgn = id->pgn & 0x3FFFFU;

	if (j1939_pgn_is_pdu1(pgn)) {
		pgn = (pgn & 0x3FF00U) | id->da;
	}
	return ((uint32_t)(id->prio & 0x7U) << 26) | (pgn << 8) | id->sa;
}

void j1939_id_decode(uint32_t can_id, struct j1939_id *id)
{
	const uint32_t pgn = (can_id >> 8) & 0x3FFFFU;

	id->prio = (uint8_t)((can_id >> 26) & 0x7U);
	id->sa = (uint8_t)(can_id & 0xFFU);
	if (j1939_pgn_is_pdu1(pgn)) {
		id->da = (uint8_t)(pgn & 0xFFU);
		id->pgn = pgn & 0x3FF00U;
	} else {
		id->da = J1939_ADDR_GLOBAL;
		id->pgn = pgn;
	}
}

/* --------------------------------------------------------- DTC and DM1 */
void j1939_dtc_pack(const struct j1939_dtc *dtc, uint8_t out[4])
{
	const uint32_t spn = dtc->spn & J1939_SPN_MAX;

	out[0] = (uint8_t)(spn & 0xFFU);
	out[1] = (uint8_t)((spn >> 8) & 0xFFU);
	out[2] = (uint8_t)(((spn >> 16) & 0x7U) << 5) | (dtc->fmi & 0x1FU);
	out[3] = dtc->oc & 0x7FU; /* bit 7: SPN conversion method 0 */
}

void j1939_dtc_unpack(const uint8_t in[4], struct j1939_dtc *dtc)
{
	dtc->spn = (uint32_t)in[0] | ((uint32_t)in[1] << 8) | ((uint32_t)(in[2] >> 5) << 16);
	dtc->fmi = in[2] & 0x1FU;
	dtc->oc = in[3] & 0x7FU;
}

int j1939_dm_encode(const struct j1939_lamps *lamps, const struct j1939_dtc *dtcs, size_t n,
		    uint8_t *buf, size_t cap)
{
	const size_t fields = (n == 0U) ? 1U : n;
	size_t len = 2U + 4U * fields;

	if (len < 8U) {
		len = 8U;
	}
	if (cap < len) {
		return -1;
	}
	memset(buf, 0xFF, len);
	buf[0] = (uint8_t)(((lamps->mil & 0x3U) << 6) | ((lamps->red & 0x3U) << 4) |
			   ((lamps->amber & 0x3U) << 2) | (lamps->prot & 0x3U));
	buf[1] = 0xFFU; /* flash status: not available */
	if (n == 0U) {
		memset(&buf[2], 0, 4);
	}
	for (size_t i = 0; i < n; i++) {
		j1939_dtc_pack(&dtcs[i], &buf[2U + 4U * i]);
	}
	return (int)len;
}

int j1939_dm_decode(const uint8_t *buf, size_t len, struct j1939_lamps *lamps,
		    struct j1939_dtc *dtcs, size_t max)
{
	static const uint8_t zero[4] = {0, 0, 0, 0};
	static const uint8_t pad[4] = {0xFF, 0xFF, 0xFF, 0xFF};
	int n = 0;

	if (len < 6U) {
		return -1;
	}
	lamps->mil = (buf[0] >> 6) & 0x3U;
	lamps->red = (buf[0] >> 4) & 0x3U;
	lamps->amber = (buf[0] >> 2) & 0x3U;
	lamps->prot = buf[0] & 0x3U;
	for (size_t off = 2U; off + 4U <= len; off += 4U) {
		if (memcmp(&buf[off], pad, 4) == 0) {
			break;
		}
		if (off == 2U && memcmp(&buf[off], zero, 4) == 0) {
			break; /* "no DTC" */
		}
		if ((size_t)n < max) {
			j1939_dtc_unpack(&buf[off], &dtcs[n]);
		}
		n++;
	}
	return n;
}

/* ----------------------------------------------------------------- NAME */
uint64_t j1939_name_pack(const struct j1939_name *n)
{
	return ((uint64_t)(n->identity & 0x1FFFFFU)) | ((uint64_t)(n->mfr_code & 0x7FFU) << 21) |
	       ((uint64_t)(n->ecu_inst & 0x7U) << 32) | ((uint64_t)(n->func_inst & 0x1FU) << 35) |
	       ((uint64_t)n->function << 40) | ((uint64_t)(n->veh_sys & 0x7FU) << 49) |
	       ((uint64_t)(n->veh_sys_inst & 0xFU) << 56) |
	       ((uint64_t)(n->ind_group & 0x7U) << 60) | ((uint64_t)(n->arbitrary ? 1U : 0U) << 63);
}

void j1939_name_unpack(uint64_t raw, struct j1939_name *n)
{
	n->identity = (uint32_t)(raw & 0x1FFFFFU);
	n->mfr_code = (uint16_t)((raw >> 21) & 0x7FFU);
	n->ecu_inst = (uint8_t)((raw >> 32) & 0x7U);
	n->func_inst = (uint8_t)((raw >> 35) & 0x1FU);
	n->function = (uint8_t)((raw >> 40) & 0xFFU);
	n->veh_sys = (uint8_t)((raw >> 49) & 0x7FU);
	n->veh_sys_inst = (uint8_t)((raw >> 56) & 0xFU);
	n->ind_group = (uint8_t)((raw >> 60) & 0x7U);
	n->arbitrary = ((raw >> 63) & 1U) != 0U;
}

/* ------------------------------------------------- transport (sender) */
static bool due(uint32_t now, uint32_t t)
{
	return (int32_t)(now - t) >= 0;
}

static void put_pgn(uint32_t pgn, uint8_t *out)
{
	out[0] = (uint8_t)(pgn & 0xFFU);
	out[1] = (uint8_t)((pgn >> 8) & 0xFFU);
	out[2] = (uint8_t)((pgn >> 16) & 0xFFU);
}

static uint32_t get_pgn(const uint8_t *in)
{
	return (uint32_t)in[0] | ((uint32_t)in[1] << 8) | ((uint32_t)in[2] << 16);
}

void j1939_tp_abort_payload(uint8_t reason, uint32_t pgn, uint8_t out[8])
{
	out[0] = J1939_TP_ABORT;
	out[1] = reason;
	out[2] = 0xFFU;
	out[3] = 0xFFU;
	out[4] = 0xFFU;
	put_pgn(pgn, &out[5]);
}

static int send_cm(struct j1939_tp_tx *tx, const uint8_t data[8])
{
	const struct j1939_id id = {
		.prio = TP_PRIO, .pgn = J1939_PGN_TP_CM, .sa = tx->sa, .da = tx->da};

	return tx->send(tx->ctx, j1939_id_encode(&id), data);
}

static int send_dt(struct j1939_tp_tx *tx, uint8_t seq)
{
	const struct j1939_id id = {
		.prio = TP_PRIO, .pgn = J1939_PGN_TP_DT, .sa = tx->sa, .da = tx->da};
	uint8_t d[8];
	const size_t off = (size_t)(seq - 1U) * 7U;

	memset(d, 0xFF, sizeof(d));
	d[0] = seq;
	for (size_t i = 0; i < 7U && off + i < tx->size; i++) {
		d[1U + i] = tx->buf[off + i];
	}
	tx->stats.packets++;
	if (seq > tx->highest_sent) {
		tx->highest_sent = seq;
	}
	return tx->send(tx->ctx, j1939_id_encode(&id), d);
}

static void finish(struct j1939_tp_tx *tx, enum j1939_tp_result r)
{
	tx->state = J1939_TP_IDLE;
	tx->last_result = r;
	tx->result_ready = true;
	switch (r) {
	case J1939_TP_DONE:
		tx->stats.completed++;
		break;
	case J1939_TP_ABORTED_RX:
		tx->stats.aborted_rx++;
		break;
	case J1939_TP_TIMED_OUT:
		tx->stats.timeouts++;
		break;
	default:
		break;
	}
}

static void abort_session(struct j1939_tp_tx *tx, uint8_t reason, enum j1939_tp_result r)
{
	uint8_t d[8];

	j1939_tp_abort_payload(reason, tx->pgn, d);
	(void)send_cm(tx, d);
	tx->last_abort_reason = reason;
	finish(tx, r);
}

/* Reference time for the next BAM packet and for the T3 / T4 timeouts: the
 * clock read after the last send returned (rounded up by the caller's clock,
 * so a gap or timeout counted from it is never short by the sub-millisecond
 * part that a truncated now_ms drops), or now_ms without a clock.
 */
static uint32_t sent_at(const struct j1939_tp_tx *tx, uint32_t now_ms)
{
	if (tx->clock == NULL) {
		return now_ms;
	}
	const uint32_t t = tx->clock();

	return ((int32_t)(t - now_ms) > 0) ? t : now_ms;
}

void j1939_tp_tx_init(struct j1939_tp_tx *tx, j1939_send_fn send, void *ctx,
		      uint16_t bam_gap_ms)
{
	memset(tx, 0, sizeof(*tx));
	tx->send = send;
	tx->ctx = ctx;
	tx->prio = TP_PRIO;
	if (bam_gap_ms < J1939_TP_BAM_GAP_MIN_MS) {
		bam_gap_ms = J1939_TP_BAM_GAP_MIN_MS;
	}
	if (bam_gap_ms > J1939_TP_BAM_GAP_MAX_MS) {
		bam_gap_ms = J1939_TP_BAM_GAP_MAX_MS;
	}
	tx->bam_gap_ms = bam_gap_ms;
}

int j1939_tp_tx_start(struct j1939_tp_tx *tx, uint32_t pgn, uint8_t sa, uint8_t da,
		      const uint8_t *data, size_t len, uint32_t now_ms)
{
	uint8_t d[8];

	if (tx->state != J1939_TP_IDLE) {
		return -1;
	}
	if (len < 9U || len > J1939_TP_TX_BUF) {
		return -2;
	}
	memcpy(tx->buf, data, len);
	tx->pgn = pgn;
	tx->sa = sa;
	tx->da = da;
	tx->size = (uint16_t)len;
	tx->npk = (uint8_t)((len + 6U) / 7U);
	tx->next_seq = 1U;
	tx->window_end = 0U;
	tx->highest_sent = 0U;
	tx->result_ready = false;
	tx->stats.sessions++;

	d[0] = (da == J1939_ADDR_GLOBAL) ? J1939_TP_BAM : J1939_TP_RTS;
	d[1] = (uint8_t)(len & 0xFFU);
	d[2] = (uint8_t)(len >> 8);
	d[3] = tx->npk;
	d[4] = 0xFFU; /* RTS: no limit on packets per CTS; BAM: reserved */
	put_pgn(pgn, &d[5]);
	if (send_cm(tx, d) != 0) {
		return -3;
	}
	if (da == J1939_ADDR_GLOBAL) {
		tx->state = J1939_TP_BAM_SENDING;
		tx->deadline = sent_at(tx, now_ms) + tx->bam_gap_ms;
	} else {
		tx->state = J1939_TP_WAIT_CTS;
		tx->deadline = sent_at(tx, now_ms) + J1939_TP_T3_MS;
	}
	return 0;
}

void j1939_tp_tx_on_cm(struct j1939_tp_tx *tx, uint8_t from, const uint8_t data[8],
		       uint32_t now_ms)
{
	if (tx->state == J1939_TP_IDLE || tx->state == J1939_TP_BAM_SENDING || from != tx->da ||
	    get_pgn(&data[5]) != tx->pgn) {
		return;
	}
	switch (data[0]) {
	case J1939_TP_CTS: {
		const uint8_t n = data[1];
		const uint8_t next = data[2];

		if (tx->state == J1939_TP_SENDING) {
			abort_session(tx, J1939_ABORT_CTS_DURING_DT, J1939_TP_ABORTED_RX);
			return;
		}
		if (n == 0U) { /* hold the connection open */
			tx->deadline = sent_at(tx, now_ms) + J1939_TP_T4_MS;
			return;
		}
		if (next < 1U || next > tx->npk) {
			abort_session(tx, J1939_ABORT_BAD_SEQ, J1939_TP_ABORTED_RX);
			return;
		}
		if (next <= tx->highest_sent) {
			tx->stats.retransmits++;
		}
		tx->next_seq = next;
		tx->window_end = (uint8_t)((next + n - 1U > tx->npk) ? tx->npk : next + n - 1U);
		tx->state = J1939_TP_SENDING;
		tx->deadline = now_ms;
		break;
	}
	case J1939_TP_EOMA:
		if (tx->state == J1939_TP_WAIT_CTS && tx->highest_sent == tx->npk) {
			finish(tx, J1939_TP_DONE);
		}
		break;
	case J1939_TP_ABORT:
		tx->last_abort_reason = data[1];
		finish(tx, J1939_TP_ABORTED_RX);
		break;
	default:
		break;
	}
}

enum j1939_tp_result j1939_tp_tx_poll(struct j1939_tp_tx *tx, uint32_t now_ms)
{
	switch (tx->state) {
	case J1939_TP_BAM_SENDING:
		if (due(now_ms, tx->deadline)) {
			(void)send_dt(tx, tx->next_seq);
			tx->next_seq++;
			if (tx->next_seq > tx->npk) {
				finish(tx, J1939_TP_DONE);
			} else {
				tx->deadline = sent_at(tx, now_ms) + tx->bam_gap_ms;
			}
		}
		break;
	case J1939_TP_SENDING:
		while (tx->next_seq <= tx->window_end) {
			(void)send_dt(tx, tx->next_seq);
			tx->next_seq++;
		}
		tx->state = J1939_TP_WAIT_CTS;
		tx->deadline = sent_at(tx, now_ms) + J1939_TP_T3_MS;
		break;
	case J1939_TP_WAIT_CTS:
		if (due(now_ms, tx->deadline)) {
			abort_session(tx, J1939_ABORT_TIMEOUT, J1939_TP_TIMED_OUT);
		}
		break;
	default:
		break;
	}
	if (tx->result_ready) {
		tx->result_ready = false;
		return tx->last_result;
	}
	return J1939_TP_NONE;
}

uint32_t j1939_tp_tx_next_ms(const struct j1939_tp_tx *tx, uint32_t now_ms)
{
	if (tx->state == J1939_TP_IDLE) {
		return tx->result_ready ? 0U : UINT32_MAX;
	}
	if (tx->state == J1939_TP_SENDING || due(now_ms, tx->deadline)) {
		return 0U;
	}
	return tx->deadline - now_ms;
}
