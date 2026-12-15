/*
 * SAE J1939 building blocks (portable C, no RTOS headers): 29-bit CAN
 * identifier, diagnostic trouble codes and DM1/DM2 packing, the NAME used
 * in address claiming, and the transport-protocol sender (BAM and
 * connection mode RTS/CTS) as a state machine driven by a millisecond
 * clock and a send callback.
 *
 * Only values from public descriptions of J1939 are used (PGN numbers,
 * field layouts, FMI meanings, transport timeouts); see docs/j1939.md.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef J1939_J1939_H_
#define J1939_J1939_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ PGNs */
#define J1939_PGN_ACK 0x00E800U             /**< 59392 acknowledgement */
#define J1939_PGN_REQUEST 0x00EA00U         /**< 59904 request */
#define J1939_PGN_TP_DT 0x00EB00U           /**< 60160 transport data */
#define J1939_PGN_TP_CM 0x00EC00U           /**< 60416 transport connection management */
#define J1939_PGN_ADDRESS_CLAIMED 0x00EE00U /**< 60928 address claimed / cannot claim */
#define J1939_PGN_DM1 0x00FECAU             /**< 65226 active DTCs */
#define J1939_PGN_DM2 0x00FECBU             /**< 65227 previously active DTCs */
#define J1939_PGN_DM3 0x00FECCU             /**< 65228 clear previously active DTCs */
#define J1939_PGN_DM11 0x00FED3U            /**< 65235 clear active DTCs */
#define J1939_PGN_SOFT 0x00FEDAU            /**< 65242 software identification */
#define J1939_PGN_CI 0x00FEEBU              /**< 65259 component identification */
/** Proprietary B PGN used by this firmware for its motor status (own layout). */
#define J1939_PGN_MC_STATUS 0x00FF10U /**< 65296 */

#define J1939_ADDR_NULL 0xFEU   /**< "cannot claim" source address */
#define J1939_ADDR_GLOBAL 0xFFU /**< global destination */

#define J1939_PRIO_DEFAULT 6U
#define J1939_PRIO_CONTROL 3U

/** Largest message the transport protocol can carry (255 packets x 7 bytes). */
#define J1939_TP_MAX_SIZE 1785U

/* ------------------------------------------------------------ identifier */
struct j1939_id {
	uint8_t prio; /**< 0 (highest) .. 7 */
	uint32_t pgn; /**< 18-bit PGN; for PDU1 the PS byte is 0 */
	uint8_t sa;   /**< source address */
	uint8_t da;   /**< destination (PDU1) or J1939_ADDR_GLOBAL (PDU2) */
};

/** PDU1 (PF < 240): destination specific, PS = destination address. */
static inline bool j1939_pgn_is_pdu1(uint32_t pgn)
{
	return ((pgn >> 8) & 0xFFU) < 240U;
}

/** Build the 29-bit identifier. For PDU1 PGNs the PS byte of @p id->pgn is
 *  replaced by @p id->da; for PDU2 PGNs @p id->da is ignored.
 */
uint32_t j1939_id_encode(const struct j1939_id *id);

/** Split a 29-bit identifier. For PDU1 the PGN is returned with PS = 0 and
 *  the destination in da; for PDU2 da is J1939_ADDR_GLOBAL.
 */
void j1939_id_decode(uint32_t can_id, struct j1939_id *id);

/* --------------------------------------------------------- DTC and DM1 */
/** Lamp status, 2 bits each: 0 off, 1 on, 3 not available. */
struct j1939_lamps {
	uint8_t mil;   /**< malfunction indicator lamp */
	uint8_t red;   /**< red stop lamp */
	uint8_t amber; /**< amber warning lamp */
	uint8_t prot;  /**< protect lamp */
};

#define J1939_LAMP_OFF 0U
#define J1939_LAMP_ON 1U

struct j1939_dtc {
	uint32_t spn; /**< 19 bits */
	uint8_t fmi;  /**< 5 bits */
	uint8_t oc;   /**< occurrence count, 7 bits (127 = not available) */
};

#define J1939_SPN_MAX 0x7FFFFU
#define J1939_OC_MAX 126U

/** Pack one DTC into 4 bytes (SPN conversion method 0). */
void j1939_dtc_pack(const struct j1939_dtc *dtc, uint8_t out[4]);
void j1939_dtc_unpack(const uint8_t in[4], struct j1939_dtc *dtc);

/**
 * Encode a DM1/DM2 message: 2 lamp bytes, then 4 bytes per DTC. With no
 * DTC the DTC field is all zero; single-frame messages are padded with
 * 0xFF to 8 bytes.
 * @return length in bytes, or -1 if @p cap is too small
 */
int j1939_dm_encode(const struct j1939_lamps *lamps, const struct j1939_dtc *dtcs, size_t n,
		    uint8_t *buf, size_t cap);

/**
 * Decode a DM1/DM2 message. An all-zero DTC field counts as "no DTC".
 * @return number of DTCs (at most @p max are stored), or -1 if malformed
 */
int j1939_dm_decode(const uint8_t *buf, size_t len, struct j1939_lamps *lamps,
		    struct j1939_dtc *dtcs, size_t max);

/* ----------------------------------------------------------------- NAME */
struct j1939_name {
	uint32_t identity;    /**< 21 bits */
	uint16_t mfr_code;    /**< 11 bits */
	uint8_t ecu_inst;     /**< 3 bits */
	uint8_t func_inst;    /**< 5 bits */
	uint8_t function;     /**< 8 bits */
	uint8_t veh_sys;      /**< 7 bits */
	uint8_t veh_sys_inst; /**< 4 bits */
	uint8_t ind_group;    /**< 3 bits */
	bool arbitrary;       /**< arbitrary address capable */
};

uint64_t j1939_name_pack(const struct j1939_name *n);
void j1939_name_unpack(uint64_t raw, struct j1939_name *n);

/* ------------------------------------------------- transport (sender) */
/* Connection management control bytes */
#define J1939_TP_RTS 16U
#define J1939_TP_CTS 17U
#define J1939_TP_EOMA 19U
#define J1939_TP_BAM 32U
#define J1939_TP_ABORT 255U

/* Abort reasons */
#define J1939_ABORT_BUSY 1U
#define J1939_ABORT_RESOURCES 2U
#define J1939_ABORT_TIMEOUT 3U
#define J1939_ABORT_CTS_DURING_DT 4U
#define J1939_ABORT_MAX_RETRANSMIT 5U
#define J1939_ABORT_UNEXPECTED_DT 6U
#define J1939_ABORT_BAD_SEQ 7U
#define J1939_ABORT_DUP_SEQ 8U

/* Timeouts and BAM packet spacing [ms] */
#define J1939_TP_TR_MS 200U
#define J1939_TP_TH_MS 500U
#define J1939_TP_T1_MS 750U
#define J1939_TP_T2_MS 1250U
#define J1939_TP_T3_MS 1250U
#define J1939_TP_T4_MS 1050U
#define J1939_TP_BAM_GAP_MIN_MS 50U
#define J1939_TP_BAM_GAP_MAX_MS 200U

/** Largest message the firmware's sender buffers. */
#define J1939_TP_TX_BUF 256U

/** Send one 8-byte frame with a 29-bit identifier. Return 0 on success. */
typedef int (*j1939_send_fn)(void *ctx, uint32_t can_id, const uint8_t data[8]);

enum j1939_tp_state {
	J1939_TP_IDLE = 0,
	J1939_TP_BAM_SENDING, /**< BAM announced, data packets on a timer */
	J1939_TP_WAIT_CTS,    /**< RTS sent or window done; waiting for CTS / EOMA */
	J1939_TP_SENDING,     /**< CTS received; data packets of the window due */
};

enum j1939_tp_result {
	J1939_TP_NONE = 0,
	J1939_TP_DONE,       /**< BAM sent completely / EOMA received */
	J1939_TP_ABORTED_RX, /**< receiver sent Connection Abort */
	J1939_TP_TIMED_OUT,  /**< no CTS / EOMA in time; we sent Abort */
};

struct j1939_tp_stats {
	uint32_t sessions;    /**< transfers started */
	uint32_t completed;   /**< BAM finished or EOMA received */
	uint32_t aborted_rx;  /**< Abort received from the receiver */
	uint32_t timeouts;    /**< T3 / T4 expired, Abort sent */
	uint32_t retransmits; /**< CTS that asked again for already sent packets */
	uint32_t packets;     /**< data packets sent */
};

struct j1939_tp_tx {
	j1939_send_fn send;
	void *ctx;
	uint8_t prio;
	uint16_t bam_gap_ms;
	enum j1939_tp_state state;
	enum j1939_tp_result last_result;
	bool result_ready; /**< last_result not yet returned by poll */
	uint8_t last_abort_reason;
	uint32_t pgn;
	uint8_t sa;
	uint8_t da;
	uint16_t size;
	uint8_t npk;
	uint8_t next_seq;   /**< next packet to send (1-based) */
	uint8_t window_end; /**< last packet of the current CTS window */
	uint8_t highest_sent;
	uint32_t deadline; /**< ms: next BAM packet or CTS / EOMA timeout */
	uint32_t (*clock)(void); /**< optional: ms after a send returned, rounded up */
	struct j1939_tp_stats stats;
	uint8_t buf[J1939_TP_TX_BUF];
};

void j1939_tp_tx_init(struct j1939_tp_tx *tx, j1939_send_fn send, void *ctx,
		      uint16_t bam_gap_ms);

/**
 * Time BAM packets (and the T3 / T4 timeouts) from the moment the previous
 * send returned instead of from the poll time. With a send function that
 * returns once the frame has left the controller, this keeps the packets
 * at least bam_gap_ms apart on the bus even when a send was delayed
 * (shared transmit slot).
 *
 * @p clock must return milliseconds rounded UP, on the same time base as
 * the (truncated) now_ms given to poll(). A truncating clock loses up to
 * 1 ms: the next packet would be due at floor(t) + gap, which can be
 * gap - 0.99 ms after the send at t.
 */
static inline void j1939_tp_tx_set_clock(struct j1939_tp_tx *tx, uint32_t (*clock)(void))
{
	tx->clock = clock;
}

static inline bool j1939_tp_tx_busy(const struct j1939_tp_tx *tx)
{
	return tx->state != J1939_TP_IDLE;
}

/**
 * Start a transfer of 9..J1939_TP_TX_BUF bytes. @p da == J1939_ADDR_GLOBAL
 * sends a BAM, otherwise RTS/CTS to @p da. The first frame (BAM or RTS)
 * is sent immediately.
 * @return 0, -1 if busy, -2 if the size is out of range, -3 if sending failed
 */
int j1939_tp_tx_start(struct j1939_tp_tx *tx, uint32_t pgn, uint8_t sa, uint8_t da,
		      const uint8_t *data, size_t len, uint32_t now_ms);

/** Feed a TP.CM frame addressed to us (CTS, EOMA or Abort from @p from). */
void j1939_tp_tx_on_cm(struct j1939_tp_tx *tx, uint8_t from, const uint8_t data[8],
		       uint32_t now_ms);

/** Send whatever is due and handle timeouts. Returns the result of a
 *  transfer that finished in this call (or J1939_TP_NONE).
 */
enum j1939_tp_result j1939_tp_tx_poll(struct j1939_tp_tx *tx, uint32_t now_ms);

/** Milliseconds until j1939_tp_tx_poll() has something to do (UINT32_MAX = idle). */
uint32_t j1939_tp_tx_next_ms(const struct j1939_tp_tx *tx, uint32_t now_ms);

/** Build a Connection Abort frame payload. */
void j1939_tp_abort_payload(uint8_t reason, uint32_t pgn, uint8_t out[8]);

#ifdef __cplusplus
}
#endif

#endif /* J1939_J1939_H_ */
