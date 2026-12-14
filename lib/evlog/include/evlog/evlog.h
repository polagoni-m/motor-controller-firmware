/*
 * evlog: power-loss-safe, log-structured event log for NOR flash.
 *
 * Portable C11, no RTOS calls. The flash is reached through a small
 * read / program / erase interface (struct evlog_flash), so the same code
 * runs against the Zephyr flash map on the MCU, the Zephyr flash simulator
 * on native_sim, or a RAM model in unit tests.
 *
 * Layout: the partition is a ring of equal-size sectors (erase blocks).
 *
 *   sector:  [sector header][record][record]...[record][erased 0xFF ...]
 *   header:  magic u32 | sector seq u32 | erase count u32 | first record
 *            seq u32 | version u8 | reserved 3 | CRC-32 of bytes 0..19
 *   record:  len u8 | type u8 | header check u16 | record seq u32 |
 *            payload[len] | CRC-32 of header + payload | pad to write block
 *            (header check = low 16 bits of the CRC-32 of len, type, seq)
 *
 * Rules that make it power-loss safe:
 *  - Flash is only ever programmed once between erases, in address order,
 *    one record per program call. Nothing is updated in place (no "valid"
 *    flags flipped later), which also suits flash with ECC that forbids
 *    re-programming a word (STM32G4: 64-bit double-words).
 *  - A record counts only if its CRC-32 matches. A record whose header
 *    check passes but whose CRC does not (program cut while writing the
 *    payload, or a later bit error) is skipped using its length. A header
 *    that does not parse ends the readable data of that sector, and mount
 *    closes such a head sector so the next append opens a new one. No
 *    record that was reported as written is lost by a power cut.
 *  - A sector header is written only after the erase completed, so an
 *    interrupted erase leaves a sector that is ignored and erased again.
 *  - Before every program the target range is read back and checked for
 *    the erased value (blank check).
 *
 * Wear leveling: sectors are used strictly round-robin, so every sector is
 * erased once per pass over the ring and erase counts differ by at most one.
 * Each header carries the sector's erase count for end-of-life monitoring.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef EVLOG_EVLOG_H_
#define EVLOG_EVLOG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EVLOG_MAGIC 0x314C5645U /* "EVL1" */
#define EVLOG_VERSION 1U
#define EVLOG_SECTOR_HDR_SIZE 24U
#define EVLOG_REC_HDR_SIZE 8U
#define EVLOG_REC_CRC_SIZE 4U
#define EVLOG_MAX_PAYLOAD 64U
#define EVLOG_MAX_SECTORS 64U
#define EVLOG_MAX_WRITE_BLOCK 32U
#define EVLOG_ERASED 0xFFU

/** Flash access. Offsets are relative to the start of the log area. */
struct evlog_flash {
	int (*read)(void *ctx, uint32_t off, void *buf, size_t len);
	int (*prog)(void *ctx, uint32_t off, const void *buf, size_t len);
	int (*erase)(void *ctx, uint32_t off, size_t len);
	void *ctx;
	uint32_t sector_size;  /**< erase block size [B] */
	uint16_t sector_count; /**< 2..EVLOG_MAX_SECTORS */
	uint16_t write_block;  /**< program unit [B], power of two <= 32 */
};

enum evlog_sector_state {
	EVLOG_SEC_ERASED = 0,  /**< header area blank */
	EVLOG_SEC_VALID = 1,   /**< header parses and its CRC matches */
	EVLOG_SEC_CORRUPT = 2, /**< anything else (torn header, partial erase) */
};

struct evlog_stats {
	uint32_t records;         /**< records appended since mount */
	uint32_t payload_bytes;   /**< payload bytes appended since mount */
	uint32_t prog_bytes;      /**< bytes programmed (headers, CRC, padding included) */
	uint32_t erases;          /**< sector erases since mount */
	uint32_t read_bytes;      /**< bytes read (scans, blank checks, walks) */
	uint32_t torn_records;    /**< bad records found by mount (CRC or header) */
	uint32_t skipped_records; /**< records skipped by walks (bad CRC) */
	uint32_t sectors_closed;  /**< sectors closed early (torn record, failed blank check / program) */
	uint32_t corrupt_sectors; /**< sectors with a corrupt header at mount */
};

struct evlog_record {
	uint32_t seq;   /**< record sequence number, +1 per record */
	uint8_t type;
	uint16_t len;
	const uint8_t *data;
	uint16_t sector;
	uint32_t offset; /**< within the sector */
};

/** Return non-zero to stop the walk. */
typedef int (*evlog_walk_cb)(const struct evlog_record *rec, void *arg);

struct evlog {
	const struct evlog_flash *fl;
	bool mounted;
	uint16_t head;      /**< sector being appended to */
	uint32_t head_off;  /**< next free offset in the head sector */
	uint32_t head_seq;  /**< sector sequence number of the head */
	uint32_t next_seq;  /**< sequence number of the next record */
	uint32_t data_off;  /**< first record offset (header rounded to write block) */
	uint8_t state[EVLOG_MAX_SECTORS];
	uint32_t sec_seq[EVLOG_MAX_SECTORS];
	uint32_t erase_count[EVLOG_MAX_SECTORS];
	struct evlog_stats stats;
};

/**
 * Scan the flash and recover the log state. Formats (erases the first
 * sector and writes its header) if no valid sector exists.
 * @return 0, -EINVAL (bad geometry) or -EIO (flash error)
 */
int evlog_mount(struct evlog *log, const struct evlog_flash *fl);

/**
 * Append one record. Opens (erases) the next sector when the head is full;
 * the oldest records are dropped once the ring wraps.
 * @return record sequence number (>= 0), -EINVAL, -EMSGSIZE or -EIO
 */
int64_t evlog_append(struct evlog *log, uint8_t type, const void *data, uint16_t len);

/**
 * Visit all valid records, oldest first.
 * @return number of records visited, or -EIO
 */
int evlog_walk(struct evlog *log, evlog_walk_cb cb, void *arg);

/** Erase every sector and start a new, empty log. */
int evlog_format(struct evlog *log);

/** On-flash size of a record with @p len payload bytes. */
uint32_t evlog_record_size(const struct evlog *log, uint16_t len);

/** Records that fit in one sector for payloads of @p len bytes. */
uint32_t evlog_records_per_sector(const struct evlog *log, uint16_t len);

/** Highest and lowest erase count over all sectors. */
void evlog_erase_count_range(const struct evlog *log, uint32_t *min, uint32_t *max);

/** CRC-32 (IEEE 802.3, reflected, init and xorout 0xFFFFFFFF). */
uint32_t evlog_crc32(uint32_t crc, const void *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* EVLOG_EVLOG_H_ */
