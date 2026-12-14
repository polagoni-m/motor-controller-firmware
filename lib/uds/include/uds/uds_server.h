/*
 * UDS (ISO 14229-1) diagnostic server core.
 *
 * Portable C11, no RTOS calls: the transport (ISO-TP, ISO 15765-2) and the
 * platform (clock, flash, application data) are supplied by the caller, so
 * the whole state machine is unit-tested with a fake clock and a fake
 * flash.
 *
 * Supported services
 *   0x10 DiagnosticSessionControl   default (01), programming (02), extended (03)
 *   0x11 ECUReset                   hardReset (01), softReset (03)
 *   0x22 ReadDataByIdentifier       up to UDS_RDBI_MAX_DIDS DIDs per request
 *   0x27 SecurityAccess             requestSeed (01) / sendKey (02), one level
 *   0x2E WriteDataByIdentifier      calibration DID; extended or programming
 *                                   session and security access required
 *   0x31 RoutineControl             0xFF00 eraseMemory (slot 2),
 *                                   0x0201 self-test (start / results)
 *   0x34 RequestDownload            into the second image slot
 *   0x36 TransferData
 *   0x37 RequestTransferExit        CRC-32 check of the slot read-back
 *   0x3E TesterPresent
 *
 * Long operations (slot erase, read-back verification) run as a job that
 * the caller advances with uds_server_continue(); the server answers with
 * NRC 0x78 (requestCorrectlyReceived-ResponsePending) once the job has run
 * for rcrrp_first_ms (default 0: before the first step) and again every
 * P2*server / 2 until the final response.
 *
 * SecurityAccess uses a fixed, documented seed/key transform
 * (uds_security_key()). It demonstrates the protocol flow and is NOT
 * cryptographic: anyone who reads this file can compute the key.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef UDS_UDS_SERVER_H_
#define UDS_UDS_SERVER_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Service identifiers */
#define UDS_SID_DSC 0x10U  /**< DiagnosticSessionControl */
#define UDS_SID_ER 0x11U   /**< ECUReset */
#define UDS_SID_RDBI 0x22U /**< ReadDataByIdentifier */
#define UDS_SID_SA 0x27U   /**< SecurityAccess */
#define UDS_SID_WDBI 0x2EU /**< WriteDataByIdentifier */
#define UDS_SID_RC 0x31U   /**< RoutineControl */
#define UDS_SID_RD 0x34U   /**< RequestDownload */
#define UDS_SID_TD 0x36U   /**< TransferData */
#define UDS_SID_RTE 0x37U  /**< RequestTransferExit */
#define UDS_SID_TP 0x3EU   /**< TesterPresent */
#define UDS_SID_NEG 0x7FU  /**< negative response */
#define UDS_POS(sid) ((uint8_t)((sid) + 0x40U))
#define UDS_SPRMIB 0x80U   /**< suppressPosRspMsgIndicationBit */

/* Negative response codes */
enum uds_nrc {
	UDS_NRC_GR = 0x10,     /**< generalReject */
	UDS_NRC_SNS = 0x11,    /**< serviceNotSupported */
	UDS_NRC_SFNS = 0x12,   /**< sub-functionNotSupported */
	UDS_NRC_IMLOIF = 0x13, /**< incorrectMessageLengthOrInvalidFormat */
	UDS_NRC_RTL = 0x14,    /**< responseTooLong */
	UDS_NRC_CNC = 0x22,    /**< conditionsNotCorrect */
	UDS_NRC_RSE = 0x24,    /**< requestSequenceError */
	UDS_NRC_ROOR = 0x31,   /**< requestOutOfRange */
	UDS_NRC_SAD = 0x33,    /**< securityAccessDenied */
	UDS_NRC_IK = 0x35,     /**< invalidKey */
	UDS_NRC_ENOA = 0x36,   /**< exceededNumberOfAttempts */
	UDS_NRC_RTDNE = 0x37,  /**< requiredTimeDelayNotExpired */
	UDS_NRC_UDNA = 0x70,   /**< uploadDownloadNotAccepted */
	UDS_NRC_TDS = 0x71,    /**< transferDataSuspended */
	UDS_NRC_GPF = 0x72,    /**< generalProgrammingFailure */
	UDS_NRC_WBSC = 0x73,   /**< wrongBlockSequenceCounter */
	UDS_NRC_RCRRP = 0x78,  /**< requestCorrectlyReceived-ResponsePending */
	UDS_NRC_SNSIAS = 0x7F, /**< serviceNotSupportedInActiveSession */
};

enum uds_session {
	UDS_SESSION_DEFAULT = 0x01,
	UDS_SESSION_PROGRAMMING = 0x02,
	UDS_SESSION_EXTENDED = 0x03,
};

enum uds_reset_type {
	UDS_RESET_NONE = 0x00,
	UDS_RESET_HARD = 0x01,
	UDS_RESET_SOFT = 0x03,
};

/* Data identifiers. Multi-byte values are big-endian (UDS convention). */
#define UDS_DID_ACTIVE_SESSION 0xF186U /**< u8 session (served by the core) */
#define UDS_DID_SERIAL 0xF18CU         /**< ASCII ECU serial number */
#define UDS_DID_SW_VERSION 0xF195U     /**< ASCII firmware version */
#define UDS_DID_SLOT2_STATUS 0xF1A0U   /**< u8 state, u32 length, u32 CRC-32 (core) */
#define UDS_DID_MOTOR_SPEED 0x0100U    /**< i16, 0.1 rpm (output shaft) */
#define UDS_DID_BUS_VOLTAGE 0x0101U    /**< u16, 1 mV */
#define UDS_DID_BUS_CURRENT 0x0102U    /**< i16, 1 mA (measured supply current) */
#define UDS_DID_FAULT_FLAGS 0x0103U    /**< u8 latched fault bits, u16 trip count */
#define UDS_DID_CAL_I_MAX 0x0200U      /**< u16, 1 mA: speed-loop current limit (RW) */

/* Routine identifiers */
#define UDS_RID_ERASE_MEMORY 0xFF00U /**< erase (part of) image slot 2 */
#define UDS_RID_SELF_TEST 0x0201U    /**< application self-test */

#define UDS_RC_START 0x01U
#define UDS_RC_STOP 0x02U
#define UDS_RC_RESULTS 0x03U

/** States reported in DID 0xF1A0. */
enum uds_slot_state {
	UDS_SLOT_UNKNOWN = 0,     /**< not erased since boot */
	UDS_SLOT_ERASED = 1,
	UDS_SLOT_DOWNLOADING = 2,
	UDS_SLOT_VALID = 3,       /**< last download passed the CRC check */
	UDS_SLOT_INVALID = 4,     /**< download aborted or CRC mismatch */
};

#define UDS_RDBI_MAX_DIDS 8U
#define UDS_SEED_LEN 4U
#define UDS_CRC_LEN 4U

/** Platform and application hooks. ctx is passed back unchanged. */
struct uds_ops {
	/** Read an application DID into buf. Returns the length, or
	 *  -UDS_NRC_ROOR for an unknown DID (or another negative NRC). */
	int (*read_did)(void *ctx, uint16_t did, uint8_t *buf, size_t max);
	/** Write the calibration DID. Returns 0 or a positive NRC. */
	int (*write_did)(void *ctx, uint16_t did, const uint8_t *data, size_t len);
	/** True if programming / calibration is allowed now (motor not driving). */
	bool (*idle)(void *ctx);
	/** Run the self-test; fills up to max result bytes, returns the length. */
	int (*self_test)(void *ctx, uint8_t *res, size_t max);
	/** Erase one erase block of slot 2 (index from the slot start). */
	int (*erase_block)(void *ctx, uint32_t block);
	/** Write to slot 2 at a byte offset from the slot start. */
	int (*write)(void *ctx, uint32_t offset, const uint8_t *data, size_t len);
	/** Called once after the last TransferData (pad / flush a tail). */
	int (*write_done)(void *ctx);
	/** Read back slot 2. */
	int (*read)(void *ctx, uint32_t offset, uint8_t *data, size_t len);
	/** 32-bit random number for the seed. */
	uint32_t (*random32)(void *ctx);
	/** Session changed (the application inhibits motion in programming). */
	void (*session_changed)(void *ctx, enum uds_session s);
	void *ctx;
};

struct uds_cfg {
	uint16_t p2_ms;           /**< P2server_max, reported in the 0x50 response */
	uint16_t p2_star_ms;      /**< P2*server_max (multiple of 10 ms) */
	uint32_t s3_ms;           /**< S3server: non-default session timeout */
	uint32_t rcrrp_first_ms;  /**< first 0x78 once a job has run this long */
	uint32_t sa_max_attempts; /**< failed keys before NRC 0x36 + lockout */
	uint32_t sa_delay_ms;     /**< lockout time after too many failed keys */
	uint32_t slot_addr;       /**< memoryAddress of slot 2 in 0x34 / 0xFF00 */
	uint32_t slot_size;       /**< bytes */
	uint32_t erase_block;     /**< erase granularity [bytes] */
	uint32_t verify_chunk;    /**< bytes read back per job step */
	uint16_t max_block_len;   /**< maxNumberOfBlockLength (SID + BSC + data) */
};

/** Default timing: P2 50 ms, P2* 5000 ms, S3 5000 ms, first 0x78 before
 *  the first job step, 3 key attempts, 10 s lockout, 4002-byte blocks.
 *  Slot fields are left zero. */
void uds_default_cfg(struct uds_cfg *cfg);

enum uds_job {
	UDS_JOB_NONE = 0,
	UDS_JOB_ERASE,
	UDS_JOB_VERIFY,
};

struct uds_server {
	struct uds_cfg cfg;
	struct uds_ops ops;

	enum uds_session session;
	uint32_t last_rx_ms; /**< S3 reference */

	/* SecurityAccess */
	bool unlocked;
	bool seed_valid;
	uint32_t seed;
	uint32_t sa_failed;
	bool sa_locked_out;
	uint32_t sa_lockout_start_ms;

	/* RoutineControl self-test */
	bool selftest_done;
	uint8_t selftest_res[8];
	uint8_t selftest_len;

	/* Slot 2 / download */
	enum uds_slot_state slot_state;
	uint32_t erased_len; /**< bytes from the slot start known to be erased */
	bool dl_active;
	uint32_t dl_size;
	uint32_t dl_received;
	uint8_t dl_bsc;      /**< last accepted block sequence counter */
	uint32_t img_len;
	uint32_t img_crc;    /**< CRC-32 of the slot read-back after 0x37 */

	/* Long-running job and response pending */
	enum uds_job job;
	uint8_t job_sid;
	uint16_t job_rid;
	bool job_spr;        /**< positive response was to be suppressed */
	uint32_t job_pos;
	uint32_t job_end;
	uint32_t job_crc;
	uint32_t job_expect_crc;
	uint32_t job_start_ms;
	uint32_t job_last_rcrrp_ms;
	bool job_rcrrp_sent;
	bool job_failed;

	enum uds_reset_type reset_pending;

	/* statistics */
	uint32_t n_req;
	uint32_t n_pos;
	uint32_t n_neg;
	uint32_t n_rcrrp;
	uint32_t n_s3_timeouts;
};

/** Initialise (default session, locked, no download). */
void uds_server_init(struct uds_server *s, const struct uds_cfg *cfg, const struct uds_ops *ops,
		     uint32_t now_ms);

/** Re-initialise after an ECUReset that is carried out in place (no
 *  processor reset): as uds_server_init() with the current cfg and ops,
 *  but the SecurityAccess failed-key count and a running lockout are kept,
 *  so a reset cannot be used to skip the delay. */
void uds_server_reset(struct uds_server *s, uint32_t now_ms);

/** Handle one request (a complete ISO-TP message, physically addressed).
 *  Returns the response length written to rsp (0 = no response). If
 *  uds_server_busy() is true afterwards, call uds_server_continue() until
 *  it is false; do not pass in requests meanwhile.
 */
size_t uds_server_process(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp,
			  size_t rsp_max, uint32_t now_ms);

/** True while a long job (erase / verify) is in progress. */
bool uds_server_busy(const struct uds_server *s);

/** Advance the job by one step. Returns a response to send (0x78 or the
 *  final response) or 0 if nothing is due yet.
 */
size_t uds_server_continue(struct uds_server *s, uint8_t *rsp, size_t rsp_max, uint32_t now_ms);

/** Call periodically: S3 timeout and SecurityAccess lockout expiry. */
void uds_server_tick(struct uds_server *s, uint32_t now_ms);

/** Reset requested by 0x11, to be performed after its response was sent.
 *  Returns UDS_RESET_NONE if none; clears the request. */
enum uds_reset_type uds_server_take_reset(struct uds_server *s);

/** Demonstration seed/key transform. NOT cryptographic. */
uint32_t uds_security_key(uint32_t seed);

/** CRC-32 (IEEE 802.3, same as zlib.crc32): start with 0, chain the result. */
uint32_t uds_crc32(uint32_t crc, const uint8_t *data, size_t len);

/** Short name of an NRC for logs ("ROOR", ...), "?" if unknown. */
const char *uds_nrc_name(uint8_t nrc);

#ifdef __cplusplus
}
#endif

#endif /* UDS_UDS_SERVER_H_ */
