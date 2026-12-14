/*
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <string.h>

#include "evlog/evlog.h"

#ifndef EMSGSIZE
#define EMSGSIZE 122
#endif

#define REC_BUF_SIZE (EVLOG_REC_HDR_SIZE + EVLOG_MAX_PAYLOAD + EVLOG_REC_CRC_SIZE + \
		      EVLOG_MAX_WRITE_BLOCK)

/* ---- CRC-32, nibble table (64 B of constants) ---- */

static const uint32_t crc_nibble[16] = {
	0x00000000U, 0x1DB71064U, 0x3B6E20C8U, 0x26D930ACU, 0x76DC4190U, 0x6B6B51F4U,
	0x4DB26158U, 0x5005713CU, 0xEDB88320U, 0xF00F9344U, 0xD6D6A3E8U, 0xCB61B38CU,
	0x9B64C2B0U, 0x86D3D2D4U, 0xA00AE278U, 0xBDBDF21CU,
};

uint32_t evlog_crc32(uint32_t crc, const void *data, size_t len)
{
	const uint8_t *p = data;

	crc = ~crc;
	for (size_t i = 0; i < len; i++) {
		crc ^= p[i];
		crc = (crc >> 4) ^ crc_nibble[crc & 0x0FU];
		crc = (crc >> 4) ^ crc_nibble[crc & 0x0FU];
	}
	return ~crc;
}

/* ---- little-endian helpers ---- */

static void put_u16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static uint16_t get_u16(const uint8_t *p)
{
	return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}

static uint32_t round_up(uint32_t v, uint32_t a)
{
	return (v + a - 1U) / a * a;
}

static bool all_erased(const uint8_t *p, size_t n)
{
	for (size_t i = 0; i < n; i++) {
		if (p[i] != EVLOG_ERASED) {
			return false;
		}
	}
	return true;
}

/* ---- flash wrappers with accounting ---- */

static uint32_t sec_addr(const struct evlog *log, uint16_t s)
{
	return (uint32_t)s * log->fl->sector_size;
}

static int fl_read(struct evlog *log, uint32_t off, void *buf, size_t len)
{
	log->stats.read_bytes += (uint32_t)len;
	return log->fl->read(log->fl->ctx, off, buf, len) == 0 ? 0 : -EIO;
}

static int fl_prog(struct evlog *log, uint32_t off, const void *buf, size_t len)
{
	log->stats.prog_bytes += (uint32_t)len;
	return log->fl->prog(log->fl->ctx, off, buf, len) == 0 ? 0 : -EIO;
}

static int fl_erase(struct evlog *log, uint16_t s)
{
	log->stats.erases++;
	return log->fl->erase(log->fl->ctx, sec_addr(log, s), log->fl->sector_size) == 0 ? 0
											  : -EIO;
}

/* Blank check in chunks; true if [off, off+len) reads as erased. */
static int is_blank(struct evlog *log, uint32_t off, uint32_t len, bool *blank)
{
	uint8_t buf[64];

	*blank = true;
	while (len > 0U) {
		const uint32_t n = len < sizeof(buf) ? len : (uint32_t)sizeof(buf);

		if (fl_read(log, off, buf, n) != 0) {
			return -EIO;
		}
		if (!all_erased(buf, n)) {
			*blank = false;
			return 0;
		}
		off += n;
		len -= n;
	}
	return 0;
}

/* ---- geometry ---- */

uint32_t evlog_record_size(const struct evlog *log, uint16_t len)
{
	return round_up(EVLOG_REC_HDR_SIZE + (uint32_t)len + EVLOG_REC_CRC_SIZE,
			log->fl->write_block);
}

uint32_t evlog_records_per_sector(const struct evlog *log, uint16_t len)
{
	return (log->fl->sector_size - log->data_off) / evlog_record_size(log, len);
}

static bool geometry_ok(const struct evlog_flash *fl)
{
	const uint32_t w = fl->write_block;

	if (fl->read == NULL || fl->prog == NULL || fl->erase == NULL) {
		return false;
	}
	if (fl->sector_count < 2U || fl->sector_count > EVLOG_MAX_SECTORS) {
		return false;
	}
	if (w == 0U || w > EVLOG_MAX_WRITE_BLOCK || (w & (w - 1U)) != 0U) {
		return false;
	}
	if ((fl->sector_size % w) != 0U) {
		return false;
	}
	/* at least two maximum-size records per sector */
	return fl->sector_size >= round_up(EVLOG_SECTOR_HDR_SIZE, w) +
					  2U * round_up(EVLOG_REC_HDR_SIZE + EVLOG_MAX_PAYLOAD +
								EVLOG_REC_CRC_SIZE,
							w);
}

/* ---- sector header ---- */

struct sec_hdr {
	uint32_t seq;
	uint32_t erase_count;
	uint32_t first_seq;
};

static void encode_sec_hdr(const struct sec_hdr *h, uint8_t *b)
{
	put_u32(&b[0], EVLOG_MAGIC);
	put_u32(&b[4], h->seq);
	put_u32(&b[8], h->erase_count);
	put_u32(&b[12], h->first_seq);
	b[16] = EVLOG_VERSION;
	b[17] = 0U;
	b[18] = 0U;
	b[19] = 0U;
	put_u32(&b[20], evlog_crc32(0U, b, 20U));
}

static enum evlog_sector_state decode_sec_hdr(const uint8_t *b, struct sec_hdr *h)
{
	if (all_erased(b, EVLOG_SECTOR_HDR_SIZE)) {
		return EVLOG_SEC_ERASED;
	}
	if (get_u32(&b[0]) != EVLOG_MAGIC || b[16] != EVLOG_VERSION ||
	    get_u32(&b[20]) != evlog_crc32(0U, b, 20U)) {
		return EVLOG_SEC_CORRUPT;
	}
	h->seq = get_u32(&b[4]);
	h->erase_count = get_u32(&b[8]);
	h->first_seq = get_u32(&b[12]);
	return EVLOG_SEC_VALID;
}

static int read_sec_hdr(struct evlog *log, uint16_t s, struct sec_hdr *h,
			enum evlog_sector_state *st)
{
	uint8_t b[EVLOG_SECTOR_HDR_SIZE];

	if (fl_read(log, sec_addr(log, s), b, sizeof(b)) != 0) {
		return -EIO;
	}
	*st = decode_sec_hdr(b, h);
	return 0;
}

/* ---- records ---- */

static uint16_t rec_hdr_check(const uint8_t *hdr)
{
	uint8_t tmp[6];

	tmp[0] = hdr[0];
	tmp[1] = hdr[1];
	memcpy(&tmp[2], &hdr[4], 4);
	return (uint16_t)evlog_crc32(0U, tmp, sizeof(tmp));
}

enum scan_result {
	SCAN_OK,   /* valid record */
	SCAN_END,  /* erased: end of data in this sector */
	SCAN_BAD,  /* header valid, CRC wrong: skip @size bytes */
	SCAN_TORN, /* header does not parse: record boundaries unknown */
};

/*
 * Parse the record at @p off of sector @p s into @p rec (data points into
 * @p buf). Record sequence numbers must be at least @p min_seq.
 */
static int scan_record(struct evlog *log, uint16_t s, uint32_t off, uint32_t min_seq,
		       uint8_t *buf, struct evlog_record *rec, uint32_t *size,
		       enum scan_result *res)
{
	const uint32_t ss = log->fl->sector_size;

	if (off + EVLOG_REC_HDR_SIZE > ss) {
		*res = SCAN_END;
		return 0;
	}
	if (fl_read(log, sec_addr(log, s) + off, buf, EVLOG_REC_HDR_SIZE) != 0) {
		return -EIO;
	}
	if (all_erased(buf, EVLOG_REC_HDR_SIZE)) {
		*res = SCAN_END;
		return 0;
	}

	const uint8_t len = buf[0];
	const uint32_t seq = get_u32(&buf[4]);

	*res = SCAN_TORN;
	if (get_u16(&buf[2]) != rec_hdr_check(buf) || len > EVLOG_MAX_PAYLOAD ||
	    seq < min_seq) {
		return 0;
	}
	const uint32_t sz = evlog_record_size(log, len);

	if (off + sz > ss) {
		return 0;
	}
	*size = sz;
	if (fl_read(log, sec_addr(log, s) + off + EVLOG_REC_HDR_SIZE, &buf[EVLOG_REC_HDR_SIZE],
		    len + EVLOG_REC_CRC_SIZE) != 0) {
		return -EIO;
	}
	if (get_u32(&buf[EVLOG_REC_HDR_SIZE + len]) !=
	    evlog_crc32(0U, buf, EVLOG_REC_HDR_SIZE + len)) {
		*res = SCAN_BAD;
		return 0;
	}
	rec->seq = seq;
	rec->type = buf[1];
	rec->len = len;
	rec->data = &buf[EVLOG_REC_HDR_SIZE];
	rec->sector = s;
	rec->offset = off;
	*res = SCAN_OK;
	return 0;
}

/* ---- sector rotation ---- */

/* Erase the sector after the head and make it the new head. Erased
 * sectors are never trusted as blank: an interrupted erase can read back
 * as 0xFF with weakly erased cells.
 */
static int open_next_sector(struct evlog *log)
{
	const uint16_t next = (uint16_t)((log->head + 1U) % log->fl->sector_count);
	const uint32_t ec = log->erase_count[next];
	uint8_t b[EVLOG_MAX_WRITE_BLOCK > EVLOG_SECTOR_HDR_SIZE ? EVLOG_MAX_WRITE_BLOCK
								  : EVLOG_SECTOR_HDR_SIZE];
	const struct sec_hdr h = {
		.seq = log->head_seq + 1U,
		.erase_count = ec + 1U,
		.first_seq = log->next_seq,
	};

	/* Forget the sector before touching it: if the erase is cut, the
	 * in-RAM state must not point at it.
	 */
	log->state[next] = EVLOG_SEC_CORRUPT;
	log->erase_count[next] = ec + 1U;
	if (fl_erase(log, next) != 0) {
		return -EIO;
	}
	log->state[next] = EVLOG_SEC_ERASED;

	memset(b, EVLOG_ERASED, sizeof(b));
	encode_sec_hdr(&h, b);
	if (fl_prog(log, sec_addr(log, next), b, log->data_off) != 0) {
		log->state[next] = EVLOG_SEC_CORRUPT;
		return -EIO;
	}
	log->state[next] = EVLOG_SEC_VALID;
	log->sec_seq[next] = h.seq;
	log->head = next;
	log->head_seq = h.seq;
	log->head_off = log->data_off;
	return 0;
}

static void close_head(struct evlog *log)
{
	log->head_off = log->fl->sector_size;
	log->stats.sectors_closed++;
}

/* ---- public API ---- */

int evlog_mount(struct evlog *log, const struct evlog_flash *fl)
{
	struct sec_hdr h;
	enum evlog_sector_state st;
	bool any_valid = false;
	uint32_t head_first_seq = 0U;

	memset(log, 0, sizeof(*log));
	if (fl == NULL || !geometry_ok(fl)) {
		return -EINVAL;
	}
	log->fl = fl;
	log->data_off = round_up(EVLOG_SECTOR_HDR_SIZE, fl->write_block);

	for (uint16_t s = 0; s < fl->sector_count; s++) {
		if (read_sec_hdr(log, s, &h, &st) != 0) {
			return -EIO;
		}
		log->state[s] = (uint8_t)st;
		if (st == EVLOG_SEC_CORRUPT) {
			log->stats.corrupt_sectors++;
		}
		if (st != EVLOG_SEC_VALID) {
			continue;
		}
		log->sec_seq[s] = h.seq;
		log->erase_count[s] = h.erase_count;
		if (!any_valid || h.seq > log->head_seq) {
			any_valid = true;
			log->head = s;
			log->head_seq = h.seq;
			head_first_seq = h.first_seq;
		}
	}

	/* Sectors without a valid header lost their erase count (blank, or
	 * the erase/header write was cut): assume the highest known count.
	 */
	uint32_t ec_max = 0U;

	for (uint16_t s = 0; s < fl->sector_count; s++) {
		if (log->state[s] == EVLOG_SEC_VALID && log->erase_count[s] > ec_max) {
			ec_max = log->erase_count[s];
		}
	}
	for (uint16_t s = 0; s < fl->sector_count; s++) {
		if (log->state[s] != EVLOG_SEC_VALID) {
			log->erase_count[s] = ec_max;
		}
	}

	log->mounted = true;
	if (!any_valid) {
		/* Empty or unrecognisable partition: start at sector 0. */
		log->head = (uint16_t)(fl->sector_count - 1U);
		log->head_seq = 0U;
		log->next_seq = 0U;
		const uint32_t corrupt = log->stats.corrupt_sectors;
		const int ret = open_next_sector(log);

		log->stats.corrupt_sectors = corrupt;
		return ret;
	}

	/* Find the end of the data in the head sector. */
	uint8_t buf[REC_BUF_SIZE];
	struct evlog_record rec;
	uint32_t off = log->data_off;

	log->next_seq = head_first_seq;
	while (true) {
		enum scan_result res;
		uint32_t sz = 0U;

		if (scan_record(log, log->head, off, log->next_seq, buf, &rec, &sz, &res) != 0) {
			return -EIO;
		}
		if (res == SCAN_OK) {
			log->next_seq = rec.seq + 1U;
			off += sz;
			continue;
		}
		if (res == SCAN_BAD) {
			/* e.g. program cut in the payload: never written over */
			log->stats.torn_records++;
			off += sz;
			continue;
		}
		if (res == SCAN_END) {
			log->head_off = off;
		} else {
			log->stats.torn_records++;
			close_head(log);
		}
		break;
	}
	return 0;
}

int64_t evlog_append(struct evlog *log, uint8_t type, const void *data, uint16_t len)
{
	if (log == NULL || !log->mounted || (data == NULL && len > 0U)) {
		return -EINVAL;
	}
	if (len > EVLOG_MAX_PAYLOAD) {
		return -EMSGSIZE;
	}

	const uint32_t sz = evlog_record_size(log, len);
	uint8_t buf[REC_BUF_SIZE];

	memset(buf, EVLOG_ERASED, sz);
	buf[0] = (uint8_t)len;
	buf[1] = type;
	put_u32(&buf[4], log->next_seq);
	put_u16(&buf[2], rec_hdr_check(buf));
	if (len > 0U) {
		memcpy(&buf[EVLOG_REC_HDR_SIZE], data, len);
	}
	put_u32(&buf[EVLOG_REC_HDR_SIZE + len], evlog_crc32(0U, buf, EVLOG_REC_HDR_SIZE + len));

	/* At most one retry in a fresh sector after a failed blank check or
	 * program error.
	 */
	for (int attempt = 0; attempt < 2; attempt++) {
		bool blank;

		if (log->head_off + sz > log->fl->sector_size) {
			if (open_next_sector(log) != 0) {
				return -EIO;
			}
		}
		const uint32_t addr = sec_addr(log, log->head) + log->head_off;

		if (is_blank(log, addr, sz, &blank) != 0) {
			return -EIO;
		}
		if (!blank) {
			close_head(log);
			continue;
		}
		if (fl_prog(log, addr, buf, sz) != 0) {
			close_head(log);
			continue;
		}
		log->head_off += sz;
		log->stats.records++;
		log->stats.payload_bytes += len;
		return (int64_t)log->next_seq++;
	}
	return -EIO;
}

int evlog_walk(struct evlog *log, evlog_walk_cb cb, void *arg)
{
	uint16_t order[EVLOG_MAX_SECTORS];
	uint16_t n = 0U;
	int visited = 0;
	uint8_t buf[REC_BUF_SIZE];

	if (log == NULL || !log->mounted) {
		return -EINVAL;
	}

	/* Valid sectors sorted by sector sequence number (oldest first). */
	for (uint16_t s = 0; s < log->fl->sector_count; s++) {
		if (log->state[s] != EVLOG_SEC_VALID) {
			continue;
		}
		uint16_t i = n++;

		while (i > 0U && log->sec_seq[order[i - 1U]] > log->sec_seq[s]) {
			order[i] = order[i - 1U];
			i--;
		}
		order[i] = s;
	}

	for (uint16_t k = 0; k < n; k++) {
		const uint16_t s = order[k];
		struct sec_hdr h;
		enum evlog_sector_state st;

		if (read_sec_hdr(log, s, &h, &st) != 0) {
			return -EIO;
		}
		if (st != EVLOG_SEC_VALID) {
			continue;
		}
		uint32_t off = log->data_off;
		uint32_t seq = h.first_seq;

		while (true) {
			struct evlog_record rec;
			enum scan_result res;
			uint32_t sz = 0U;

			if (s == log->head && off >= log->head_off) {
				break;
			}
			if (scan_record(log, s, off, seq, buf, &rec, &sz, &res) != 0) {
				return -EIO;
			}
			if (res == SCAN_BAD) {
				log->stats.skipped_records++;
				off += sz;
				continue;
			}
			if (res != SCAN_OK) {
				break;
			}
			visited++;
			if (cb != NULL && cb(&rec, arg) != 0) {
				return visited;
			}
			off += sz;
			seq = rec.seq + 1U;
		}
	}
	return visited;
}

int evlog_format(struct evlog *log)
{
	if (log == NULL || log->fl == NULL) {
		return -EINVAL;
	}
	const struct evlog_flash *fl = log->fl;

	/* Erase sectors 1..N-1, then open sector 0 as the new head (that
	 * erases it). Sector and record sequence numbers keep counting up, so
	 * an interrupted format still mounts to a consistent (older) log.
	 *
	 * The head is closed first: if an erase fails, the head may already
	 * be erased (no header any more), and an append that kept writing
	 * there would report success for a record that mount cannot find.
	 * With the head closed the next append opens a fresh sector.
	 */
	log->head_off = fl->sector_size;
	for (uint16_t s = 1; s < fl->sector_count; s++) {
		log->state[s] = EVLOG_SEC_CORRUPT;
		log->erase_count[s]++;
		if (fl_erase(log, s) != 0) {
			return -EIO;
		}
		log->state[s] = EVLOG_SEC_ERASED;
	}
	log->head = (uint16_t)(fl->sector_count - 1U);
	return open_next_sector(log);
}

void evlog_erase_count_range(const struct evlog *log, uint32_t *min, uint32_t *max)
{
	uint32_t lo = UINT32_MAX;
	uint32_t hi = 0U;

	for (uint16_t s = 0; s < log->fl->sector_count; s++) {
		const uint32_t e = log->erase_count[s];

		lo = e < lo ? e : lo;
		hi = e > hi ? e : hi;
	}
	*min = lo;
	*max = hi;
}
