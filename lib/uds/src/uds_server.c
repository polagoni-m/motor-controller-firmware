/*
 * UDS (ISO 14229-1) diagnostic server core. See uds/uds_server.h.
 *
 * NRC precedence follows the general order of ISO 14229-1 (service
 * supported -> supported in the active session -> message length ->
 * sub-function -> request-specific checks), simplified where the standard
 * leaves room.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <string.h>

#include "uds/uds_server.h"

#define UDS_NRC_BRR 0x21U /* busyRepeatRequest: request while a job runs */

void uds_default_cfg(struct uds_cfg *cfg)
{
	memset(cfg, 0, sizeof(*cfg));
	cfg->p2_ms = 50U;
	cfg->p2_star_ms = 5000U;
	cfg->s3_ms = 5000U;
	cfg->rcrrp_first_ms = 0U;
	cfg->sa_max_attempts = 3U;
	cfg->sa_delay_ms = 10000U;
	cfg->verify_chunk = 4096U;
	cfg->max_block_len = 4002U;
}

/* ---------------------------------------------------------------------- */
/* helpers                                                                */
/* ---------------------------------------------------------------------- */

static uint16_t get_be16(const uint8_t *p)
{
	return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static void put_be16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v >> 8);
	p[1] = (uint8_t)v;
}

static void put_be32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v >> 24);
	p[1] = (uint8_t)(v >> 16);
	p[2] = (uint8_t)(v >> 8);
	p[3] = (uint8_t)v;
}

static uint32_t get_be(const uint8_t *p, uint32_t n)
{
	uint32_t v = 0U;

	for (uint32_t i = 0; i < n; i++) {
		v = (v << 8) | p[i];
	}
	return v;
}

static size_t nrc(struct uds_server *s, uint8_t *rsp, uint8_t sid, uint8_t code)
{
	rsp[0] = UDS_SID_NEG;
	rsp[1] = sid;
	rsp[2] = code;
	if (code != UDS_NRC_RCRRP) {
		s->n_neg++;
	}
	return 3U;
}

uint32_t uds_crc32(uint32_t crc, const uint8_t *data, size_t len)
{
	crc = ~crc;
	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
		}
	}
	return ~crc;
}

uint32_t uds_security_key(uint32_t seed)
{
	/* Fixed XOR, rotate and add. Demonstration only: NOT cryptographic. */
	uint32_t k = seed ^ 0x5A3CC3A5U;

	k = (k << 7) | (k >> 25);
	return k + 0x13579BDFU;
}

const char *uds_nrc_name(uint8_t code)
{
	switch (code) {
	case UDS_NRC_GR:
		return "GR";
	case UDS_NRC_SNS:
		return "SNS";
	case UDS_NRC_SFNS:
		return "SFNS";
	case UDS_NRC_IMLOIF:
		return "IMLOIF";
	case UDS_NRC_RTL:
		return "RTL";
	case UDS_NRC_BRR:
		return "BRR";
	case UDS_NRC_CNC:
		return "CNC";
	case UDS_NRC_RSE:
		return "RSE";
	case UDS_NRC_ROOR:
		return "ROOR";
	case UDS_NRC_SAD:
		return "SAD";
	case UDS_NRC_IK:
		return "IK";
	case UDS_NRC_ENOA:
		return "ENOA";
	case UDS_NRC_RTDNE:
		return "RTDNE";
	case UDS_NRC_UDNA:
		return "UDNA";
	case UDS_NRC_TDS:
		return "TDS";
	case UDS_NRC_GPF:
		return "GPF";
	case UDS_NRC_WBSC:
		return "WBSC";
	case UDS_NRC_RCRRP:
		return "RCRRP";
	case UDS_NRC_SNSIAS:
		return "SNSIAS";
	default:
		return "?";
	}
}

static bool app_idle(struct uds_server *s)
{
	return (s->ops.idle == NULL) || s->ops.idle(s->ops.ctx);
}

static void abort_download(struct uds_server *s)
{
	if (s->dl_active) {
		s->dl_active = false;
		s->slot_state = UDS_SLOT_INVALID;
		s->erased_len = 0U; /* partly written: needs a new erase */
	}
}

static void set_session(struct uds_server *s, enum uds_session ses)
{
	/* Any session transition relocks security and ends a download. */
	s->unlocked = false;
	s->seed_valid = false;
	abort_download(s);
	s->selftest_done = false;
	s->session = ses;
	if (s->ops.session_changed != NULL) {
		s->ops.session_changed(s->ops.ctx, ses);
	}
}

static void lockout_update(struct uds_server *s, uint32_t now_ms)
{
	if (s->sa_locked_out && (now_ms - s->sa_lockout_start_ms) >= s->cfg.sa_delay_ms) {
		s->sa_locked_out = false;
	}
}

void uds_server_init(struct uds_server *s, const struct uds_cfg *cfg, const struct uds_ops *ops,
		     uint32_t now_ms)
{
	memset(s, 0, sizeof(*s));
	s->cfg = *cfg;
	s->ops = *ops;
	s->session = UDS_SESSION_DEFAULT;
	s->last_rx_ms = now_ms;
	s->slot_state = UDS_SLOT_UNKNOWN;
}

void uds_server_reset(struct uds_server *s, uint32_t now_ms)
{
	/* Keep the failed-key count and a running lockout: otherwise an
	 * ECUReset after the third wrong key would skip the delay.
	 */
	const struct uds_cfg cfg = s->cfg;
	const struct uds_ops ops = s->ops;
	const uint32_t failed = s->sa_failed;
	const bool locked_out = s->sa_locked_out;
	const uint32_t lockout_start = s->sa_lockout_start_ms;

	uds_server_init(s, &cfg, &ops, now_ms);
	s->sa_failed = failed;
	s->sa_locked_out = locked_out;
	s->sa_lockout_start_ms = lockout_start;
}

/* ---------------------------------------------------------------------- */
/* 0x10 DiagnosticSessionControl                                          */
/* ---------------------------------------------------------------------- */

static size_t svc_dsc(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp)
{
	if (len < 2U) {
		return nrc(s, rsp, UDS_SID_DSC, UDS_NRC_IMLOIF);
	}
	const uint8_t sub = req[1] & 0x7FU;
	const bool spr = (req[1] & UDS_SPRMIB) != 0U;

	if (sub != UDS_SESSION_DEFAULT && sub != UDS_SESSION_PROGRAMMING &&
	    sub != UDS_SESSION_EXTENDED) {
		return nrc(s, rsp, UDS_SID_DSC, UDS_NRC_SFNS);
	}
	if (len != 2U) {
		return nrc(s, rsp, UDS_SID_DSC, UDS_NRC_IMLOIF);
	}
	/* programming only via extended; no way back from programming to
	 * extended (leave through default or a reset) */
	if (sub == UDS_SESSION_PROGRAMMING &&
	    (s->session == UDS_SESSION_DEFAULT || !app_idle(s))) {
		return nrc(s, rsp, UDS_SID_DSC, UDS_NRC_CNC);
	}
	if (sub == UDS_SESSION_EXTENDED && s->session == UDS_SESSION_PROGRAMMING) {
		return nrc(s, rsp, UDS_SID_DSC, UDS_NRC_CNC);
	}
	set_session(s, (enum uds_session)sub);
	s->n_pos++;
	if (spr) {
		return 0U;
	}
	rsp[0] = UDS_POS(UDS_SID_DSC);
	rsp[1] = sub;
	put_be16(&rsp[2], s->cfg.p2_ms);
	put_be16(&rsp[4], (uint16_t)(s->cfg.p2_star_ms / 10U));
	return 6U;
}

/* ---------------------------------------------------------------------- */
/* 0x11 ECUReset                                                          */
/* ---------------------------------------------------------------------- */

static size_t svc_er(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp)
{
	if (len < 2U) {
		return nrc(s, rsp, UDS_SID_ER, UDS_NRC_IMLOIF);
	}
	const uint8_t sub = req[1] & 0x7FU;

	if (sub != UDS_RESET_HARD && sub != UDS_RESET_SOFT) {
		return nrc(s, rsp, UDS_SID_ER, UDS_NRC_SFNS);
	}
	if (len != 2U) {
		return nrc(s, rsp, UDS_SID_ER, UDS_NRC_IMLOIF);
	}
	s->reset_pending = (enum uds_reset_type)sub;
	s->n_pos++;
	if (req[1] & UDS_SPRMIB) {
		return 0U;
	}
	rsp[0] = UDS_POS(UDS_SID_ER);
	rsp[1] = sub;
	return 2U;
}

/* ---------------------------------------------------------------------- */
/* 0x3E TesterPresent                                                     */
/* ---------------------------------------------------------------------- */

static size_t svc_tp(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp)
{
	if (len < 2U) {
		return nrc(s, rsp, UDS_SID_TP, UDS_NRC_IMLOIF);
	}
	if ((req[1] & 0x7FU) != 0x00U) {
		return nrc(s, rsp, UDS_SID_TP, UDS_NRC_SFNS);
	}
	if (len != 2U) {
		return nrc(s, rsp, UDS_SID_TP, UDS_NRC_IMLOIF);
	}
	s->n_pos++;
	if (req[1] & UDS_SPRMIB) {
		return 0U;
	}
	rsp[0] = UDS_POS(UDS_SID_TP);
	rsp[1] = 0x00U;
	return 2U;
}

/* ---------------------------------------------------------------------- */
/* 0x22 ReadDataByIdentifier                                              */
/* ---------------------------------------------------------------------- */

/* Returns the data length, or a negative NRC. */
static int read_one(struct uds_server *s, uint16_t did, uint8_t *buf, size_t max)
{
	switch (did) {
	case UDS_DID_ACTIVE_SESSION:
		if (max < 1U) {
			return -(int)UDS_NRC_RTL;
		}
		buf[0] = (uint8_t)s->session;
		return 1;
	case UDS_DID_SLOT2_STATUS:
		if (max < 9U) {
			return -(int)UDS_NRC_RTL;
		}
		buf[0] = (uint8_t)s->slot_state;
		put_be32(&buf[1], s->dl_active ? s->dl_received : s->img_len);
		put_be32(&buf[5], s->img_crc);
		return 9;
	default:
		if (s->ops.read_did == NULL) {
			return -(int)UDS_NRC_ROOR;
		}
		return s->ops.read_did(s->ops.ctx, did, buf, max);
	}
}

static size_t svc_rdbi(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp,
		       size_t rsp_max)
{
	if (len < 3U || ((len - 1U) % 2U) != 0U || (len - 1U) / 2U > UDS_RDBI_MAX_DIDS) {
		return nrc(s, rsp, UDS_SID_RDBI, UDS_NRC_IMLOIF);
	}
	size_t pos = 1U;
	uint32_t found = 0U;

	rsp[0] = UDS_POS(UDS_SID_RDBI);
	for (size_t i = 1U; i < len; i += 2U) {
		const uint16_t did = get_be16(&req[i]);

		if (pos + 2U >= rsp_max) {
			return nrc(s, rsp, UDS_SID_RDBI, UDS_NRC_RTL);
		}
		const int n = read_one(s, did, &rsp[pos + 2U], rsp_max - pos - 2U);

		if (n == -(int)UDS_NRC_ROOR) {
			continue; /* unsupported DIDs are skipped */
		}
		if (n < 0) {
			return nrc(s, rsp, UDS_SID_RDBI, (uint8_t)(-n));
		}
		put_be16(&rsp[pos], did);
		pos += 2U + (size_t)n;
		found++;
	}
	if (found == 0U) {
		return nrc(s, rsp, UDS_SID_RDBI, UDS_NRC_ROOR);
	}
	s->n_pos++;
	return pos;
}

/* ---------------------------------------------------------------------- */
/* 0x2E WriteDataByIdentifier                                             */
/* ---------------------------------------------------------------------- */

static size_t svc_wdbi(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp)
{
	if (s->session == UDS_SESSION_DEFAULT) {
		return nrc(s, rsp, UDS_SID_WDBI, UDS_NRC_SNSIAS);
	}
	if (len < 4U) {
		return nrc(s, rsp, UDS_SID_WDBI, UDS_NRC_IMLOIF);
	}
	const uint16_t did = get_be16(&req[1]);

	if (did != UDS_DID_CAL_I_MAX) {
		/* unknown or read-only DID */
		return nrc(s, rsp, UDS_SID_WDBI, UDS_NRC_ROOR);
	}
	if (len != 3U + 2U) {
		return nrc(s, rsp, UDS_SID_WDBI, UDS_NRC_IMLOIF);
	}
	if (!s->unlocked) {
		return nrc(s, rsp, UDS_SID_WDBI, UDS_NRC_SAD);
	}
	if (!app_idle(s)) {
		return nrc(s, rsp, UDS_SID_WDBI, UDS_NRC_CNC);
	}
	const int r = (s->ops.write_did != NULL) ? s->ops.write_did(s->ops.ctx, did, &req[3], 2U)
						 : (int)UDS_NRC_CNC;

	if (r != 0) {
		return nrc(s, rsp, UDS_SID_WDBI, (uint8_t)r);
	}
	s->n_pos++;
	rsp[0] = UDS_POS(UDS_SID_WDBI);
	put_be16(&rsp[1], did);
	return 3U;
}

/* ---------------------------------------------------------------------- */
/* 0x27 SecurityAccess                                                    */
/* ---------------------------------------------------------------------- */

static size_t svc_sa(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp,
		     uint32_t now_ms)
{
	if (s->session == UDS_SESSION_DEFAULT) {
		return nrc(s, rsp, UDS_SID_SA, UDS_NRC_SNSIAS);
	}
	if (len < 2U) {
		return nrc(s, rsp, UDS_SID_SA, UDS_NRC_IMLOIF);
	}
	const uint8_t sub = req[1] & 0x7FU;
	const bool spr = (req[1] & UDS_SPRMIB) != 0U;

	lockout_update(s, now_ms);

	if (sub == 0x01U) { /* requestSeed */
		if (len != 2U) {
			return nrc(s, rsp, UDS_SID_SA, UDS_NRC_IMLOIF);
		}
		if (s->sa_locked_out) {
			return nrc(s, rsp, UDS_SID_SA, UDS_NRC_RTDNE);
		}
		uint32_t seed = 0U; /* already unlocked: zero seed */

		if (!s->unlocked) {
			seed = (s->ops.random32 != NULL) ? s->ops.random32(s->ops.ctx) : 0x12345678U;
			if (seed == 0U) {
				seed = 1U;
			}
			s->seed = seed;
			s->seed_valid = true;
		}
		s->n_pos++;
		if (spr) {
			return 0U;
		}
		rsp[0] = UDS_POS(UDS_SID_SA);
		rsp[1] = sub;
		put_be32(&rsp[2], seed);
		return 2U + UDS_SEED_LEN;
	}
	if (sub == 0x02U) { /* sendKey */
		if (len != 2U + UDS_SEED_LEN) {
			return nrc(s, rsp, UDS_SID_SA, UDS_NRC_IMLOIF);
		}
		if (!s->seed_valid) {
			return nrc(s, rsp, UDS_SID_SA, UDS_NRC_RSE);
		}
		s->seed_valid = false; /* a seed is good for one key attempt */
		if (get_be(&req[2], 4U) != uds_security_key(s->seed)) {
			s->sa_failed++;
			if (s->sa_failed >= s->cfg.sa_max_attempts) {
				s->sa_failed = 0U;
				s->sa_locked_out = true;
				s->sa_lockout_start_ms = now_ms;
				return nrc(s, rsp, UDS_SID_SA, UDS_NRC_ENOA);
			}
			return nrc(s, rsp, UDS_SID_SA, UDS_NRC_IK);
		}
		s->unlocked = true;
		s->sa_failed = 0U;
		s->n_pos++;
		if (spr) {
			return 0U;
		}
		rsp[0] = UDS_POS(UDS_SID_SA);
		rsp[1] = sub;
		return 2U;
	}
	return nrc(s, rsp, UDS_SID_SA, UDS_NRC_SFNS);
}

/* ---------------------------------------------------------------------- */
/* 0x31 RoutineControl                                                    */
/* ---------------------------------------------------------------------- */

static size_t rc_erase(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp,
		       uint8_t type, bool spr, uint32_t now_ms)
{
	if (s->session != UDS_SESSION_PROGRAMMING) {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_ROOR); /* routine not in this session */
	}
	if (type != UDS_RC_START) {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_SFNS);
	}
	uint32_t size = s->cfg.slot_size;

	if (len == 4U) {
		/* no option record: the whole slot */
	} else if (len == 4U + 1U + 8U) {
		if (req[4] != 0x44U) {
			return nrc(s, rsp, UDS_SID_RC, UDS_NRC_ROOR);
		}
		const uint32_t addr = get_be(&req[5], 4U);

		size = get_be(&req[9], 4U);
		if (addr != s->cfg.slot_addr || size == 0U || size > s->cfg.slot_size) {
			return nrc(s, rsp, UDS_SID_RC, UDS_NRC_ROOR);
		}
	} else {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_IMLOIF);
	}
	if (!s->unlocked) {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_SAD);
	}
	if (s->dl_active || !app_idle(s)) {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_CNC);
	}
	s->job = UDS_JOB_ERASE;
	s->job_sid = UDS_SID_RC;
	s->job_rid = UDS_RID_ERASE_MEMORY;
	s->job_spr = spr;
	s->job_pos = 0U;
	s->job_end = (size + s->cfg.erase_block - 1U) / s->cfg.erase_block;
	s->job_start_ms = now_ms;
	s->job_rcrrp_sent = false;
	s->job_failed = false;
	s->erased_len = 0U;
	s->slot_state = UDS_SLOT_UNKNOWN;
	return 0U;
}

static size_t rc_selftest(struct uds_server *s, uint8_t *rsp, uint8_t type, bool spr)
{
	if (s->session != UDS_SESSION_EXTENDED) {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_ROOR);
	}
	if (type == UDS_RC_START) {
		if (!app_idle(s)) {
			return nrc(s, rsp, UDS_SID_RC, UDS_NRC_CNC);
		}
		int n = (s->ops.self_test != NULL)
				? s->ops.self_test(s->ops.ctx, s->selftest_res, sizeof(s->selftest_res))
				: 0;

		if (n < 0) {
			return nrc(s, rsp, UDS_SID_RC, UDS_NRC_CNC);
		}
		s->selftest_len = (uint8_t)n;
		s->selftest_done = true;
	} else if (type == UDS_RC_RESULTS) {
		if (!s->selftest_done) {
			return nrc(s, rsp, UDS_SID_RC, UDS_NRC_RSE);
		}
	} else {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_SFNS); /* no stop for this routine */
	}
	s->n_pos++;
	if (spr) {
		return 0U;
	}
	rsp[0] = UDS_POS(UDS_SID_RC);
	rsp[1] = type;
	put_be16(&rsp[2], UDS_RID_SELF_TEST);
	memcpy(&rsp[4], s->selftest_res, s->selftest_len);
	return 4U + s->selftest_len;
}

static size_t svc_rc(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp,
		     uint32_t now_ms)
{
	if (s->session == UDS_SESSION_DEFAULT) {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_SNSIAS);
	}
	if (len < 4U) {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_IMLOIF);
	}
	const uint8_t type = req[1] & 0x7FU;
	const bool spr = (req[1] & UDS_SPRMIB) != 0U;
	const uint16_t rid = get_be16(&req[2]);

	if (type != UDS_RC_START && type != UDS_RC_STOP && type != UDS_RC_RESULTS) {
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_SFNS);
	}
	switch (rid) {
	case UDS_RID_ERASE_MEMORY:
		return rc_erase(s, req, len, rsp, type, spr, now_ms);
	case UDS_RID_SELF_TEST:
		if (len != 4U) {
			return nrc(s, rsp, UDS_SID_RC, UDS_NRC_IMLOIF);
		}
		return rc_selftest(s, rsp, type, spr);
	default:
		return nrc(s, rsp, UDS_SID_RC, UDS_NRC_ROOR);
	}
}

/* ---------------------------------------------------------------------- */
/* 0x34 / 0x36 / 0x37 download                                            */
/* ---------------------------------------------------------------------- */

static size_t svc_rd(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp)
{
	if (s->session != UDS_SESSION_PROGRAMMING) {
		return nrc(s, rsp, UDS_SID_RD, UDS_NRC_SNSIAS);
	}
	if (len < 3U) {
		return nrc(s, rsp, UDS_SID_RD, UDS_NRC_IMLOIF);
	}
	const uint8_t dfi = req[1];
	const uint32_t addr_len = req[2] & 0x0FU;
	const uint32_t size_len = req[2] >> 4;

	if (addr_len == 0U || addr_len > 4U || size_len == 0U || size_len > 4U) {
		return nrc(s, rsp, UDS_SID_RD, UDS_NRC_ROOR);
	}
	if (len != 3U + addr_len + size_len) {
		return nrc(s, rsp, UDS_SID_RD, UDS_NRC_IMLOIF);
	}
	if (!s->unlocked) {
		return nrc(s, rsp, UDS_SID_RD, UDS_NRC_SAD);
	}
	if (s->dl_active || !app_idle(s)) {
		return nrc(s, rsp, UDS_SID_RD, UDS_NRC_CNC);
	}
	const uint32_t addr = get_be(&req[3], addr_len);
	const uint32_t size = get_be(&req[3 + addr_len], size_len);

	/* no compression / encryption; the image starts at the slot start */
	if (dfi != 0x00U || addr != s->cfg.slot_addr || size == 0U || size > s->cfg.slot_size) {
		return nrc(s, rsp, UDS_SID_RD, UDS_NRC_ROOR);
	}
	if (s->erased_len < size) {
		return nrc(s, rsp, UDS_SID_RD, UDS_NRC_UDNA); /* erase the slot first */
	}
	s->dl_active = true;
	s->dl_size = size;
	s->dl_received = 0U;
	s->dl_bsc = 0U;
	s->slot_state = UDS_SLOT_DOWNLOADING;
	s->n_pos++;
	rsp[0] = UDS_POS(UDS_SID_RD);
	rsp[1] = 0x20U; /* lengthFormatIdentifier: 2-byte maxNumberOfBlockLength */
	put_be16(&rsp[2], s->cfg.max_block_len);
	return 4U;
}

static size_t svc_td(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp)
{
	if (s->session != UDS_SESSION_PROGRAMMING) {
		return nrc(s, rsp, UDS_SID_TD, UDS_NRC_SNSIAS);
	}
	if (len < 2U || len > s->cfg.max_block_len) {
		return nrc(s, rsp, UDS_SID_TD, UDS_NRC_IMLOIF);
	}
	if (!s->dl_active) {
		return nrc(s, rsp, UDS_SID_TD, UDS_NRC_RSE);
	}
	const uint8_t bsc = req[1];
	const size_t n = len - 2U;

	if (s->dl_received > 0U && bsc == s->dl_bsc) {
		/* repeated last block (lost response): acknowledge, do not rewrite */
		s->n_pos++;
		rsp[0] = UDS_POS(UDS_SID_TD);
		rsp[1] = bsc;
		return 2U;
	}
	if (bsc != (uint8_t)(s->dl_bsc + 1U)) {
		return nrc(s, rsp, UDS_SID_TD, UDS_NRC_WBSC);
	}
	if (n == 0U) {
		return nrc(s, rsp, UDS_SID_TD, UDS_NRC_IMLOIF);
	}
	if (s->dl_received + n > s->dl_size) {
		return nrc(s, rsp, UDS_SID_TD, UDS_NRC_TDS); /* more than announced */
	}
	if (s->ops.write == NULL || s->ops.write(s->ops.ctx, s->dl_received, &req[2], n) != 0) {
		abort_download(s);
		return nrc(s, rsp, UDS_SID_TD, UDS_NRC_GPF);
	}
	s->dl_received += (uint32_t)n;
	s->dl_bsc = bsc;
	s->n_pos++;
	rsp[0] = UDS_POS(UDS_SID_TD);
	rsp[1] = bsc;
	return 2U;
}

static size_t svc_rte(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp,
		      uint32_t now_ms)
{
	if (s->session != UDS_SESSION_PROGRAMMING) {
		return nrc(s, rsp, UDS_SID_RTE, UDS_NRC_SNSIAS);
	}
	if (len != 1U + UDS_CRC_LEN) {
		return nrc(s, rsp, UDS_SID_RTE, UDS_NRC_IMLOIF);
	}
	if (!s->dl_active) {
		return nrc(s, rsp, UDS_SID_RTE, UDS_NRC_RSE);
	}
	if (s->dl_received != s->dl_size) {
		return nrc(s, rsp, UDS_SID_RTE, UDS_NRC_RSE); /* not all data transferred */
	}
	s->dl_active = false;
	s->erased_len = 0U;
	if (s->ops.write_done != NULL && s->ops.write_done(s->ops.ctx) != 0) {
		s->slot_state = UDS_SLOT_INVALID;
		return nrc(s, rsp, UDS_SID_RTE, UDS_NRC_GPF);
	}
	s->job = UDS_JOB_VERIFY;
	s->job_sid = UDS_SID_RTE;
	s->job_spr = false;
	s->job_pos = 0U;
	s->job_end = s->dl_size;
	s->job_crc = 0U;
	s->job_expect_crc = get_be(&req[1], 4U);
	s->job_start_ms = now_ms;
	s->job_rcrrp_sent = false;
	s->job_failed = false;
	return 0U;
}

/* ---------------------------------------------------------------------- */
/* jobs                                                                   */
/* ---------------------------------------------------------------------- */

bool uds_server_busy(const struct uds_server *s)
{
	return s->job != UDS_JOB_NONE;
}

static void job_step(struct uds_server *s)
{
	if (s->job == UDS_JOB_ERASE) {
		if (s->ops.erase_block == NULL || s->ops.erase_block(s->ops.ctx, s->job_pos) != 0) {
			s->job_failed = true;
			return;
		}
		s->job_pos++;
		const uint64_t done = (uint64_t)s->job_pos * s->cfg.erase_block;

		s->erased_len = (done > s->cfg.slot_size) ? s->cfg.slot_size : (uint32_t)done;
	} else {
		uint8_t buf[256];
		const uint32_t end = (s->job_end - s->job_pos > s->cfg.verify_chunk)
					     ? s->job_pos + s->cfg.verify_chunk
					     : s->job_end;

		while (s->job_pos < end) {
			const uint32_t n = (end - s->job_pos > sizeof(buf)) ? (uint32_t)sizeof(buf)
									    : end - s->job_pos;

			if (s->ops.read == NULL || s->ops.read(s->ops.ctx, s->job_pos, buf, n) != 0) {
				s->job_failed = true;
				return;
			}
			s->job_crc = uds_crc32(s->job_crc, buf, n);
			s->job_pos += n;
		}
	}
}

static size_t job_finish(struct uds_server *s, uint8_t *rsp, uint32_t now_ms)
{
	const enum uds_job job = s->job;
	/* after a 0x78 the final response is always sent (ISO 14229-1) */
	const bool suppress = s->job_spr && !s->job_rcrrp_sent;

	s->job = UDS_JOB_NONE;
	s->last_rx_ms = now_ms; /* S3 restarts after the final response */

	if (job == UDS_JOB_ERASE) {
		if (s->job_failed) {
			s->erased_len = 0U;
			s->slot_state = UDS_SLOT_INVALID;
			return nrc(s, rsp, UDS_SID_RC, UDS_NRC_GPF);
		}
		s->slot_state = UDS_SLOT_ERASED;
		s->n_pos++;
		if (suppress) {
			return 0U;
		}
		rsp[0] = UDS_POS(UDS_SID_RC);
		rsp[1] = UDS_RC_START;
		put_be16(&rsp[2], UDS_RID_ERASE_MEMORY);
		rsp[4] = 0x00U; /* routineStatusRecord: erased */
		return 5U;
	}
	/* verify */
	s->img_len = s->dl_size;
	s->img_crc = s->job_crc;
	if (s->job_failed || s->job_crc != s->job_expect_crc) {
		s->slot_state = UDS_SLOT_INVALID;
		return nrc(s, rsp, UDS_SID_RTE, UDS_NRC_GPF);
	}
	s->slot_state = UDS_SLOT_VALID;
	s->n_pos++;
	rsp[0] = UDS_POS(UDS_SID_RTE);
	put_be32(&rsp[1], s->job_crc);
	return 1U + UDS_CRC_LEN;
}

size_t uds_server_continue(struct uds_server *s, uint8_t *rsp, size_t rsp_max, uint32_t now_ms)
{
	if (s->job == UDS_JOB_NONE || rsp_max < 8U) {
		return 0U;
	}
	/* 0x78 is checked before each step, so it goes out on time as long as
	 * one step is shorter than the remaining P2 / P2* margin. */
	const bool first_due = !s->job_rcrrp_sent &&
			       (now_ms - s->job_start_ms) >= s->cfg.rcrrp_first_ms;
	const bool next_due = s->job_rcrrp_sent &&
			      (now_ms - s->job_last_rcrrp_ms) >= s->cfg.p2_star_ms / 2U;

	if (first_due || next_due) {
		s->job_rcrrp_sent = true;
		s->job_last_rcrrp_ms = now_ms;
		s->n_rcrrp++;
		return nrc(s, rsp, s->job_sid, UDS_NRC_RCRRP);
	}
	job_step(s);
	if (s->job_failed || s->job_pos >= s->job_end) {
		return job_finish(s, rsp, now_ms);
	}
	return 0U;
}

/* ---------------------------------------------------------------------- */
/* dispatcher                                                             */
/* ---------------------------------------------------------------------- */

size_t uds_server_process(struct uds_server *s, const uint8_t *req, size_t len, uint8_t *rsp,
			  size_t rsp_max, uint32_t now_ms)
{
	if (len == 0U || rsp_max < 8U) {
		return 0U;
	}
	s->n_req++;
	if (s->job != UDS_JOB_NONE) {
		return nrc(s, rsp, req[0], UDS_NRC_BRR);
	}
	s->last_rx_ms = now_ms; /* any request restarts S3 */

	switch (req[0]) {
	case UDS_SID_DSC:
		return svc_dsc(s, req, len, rsp);
	case UDS_SID_ER:
		return svc_er(s, req, len, rsp);
	case UDS_SID_RDBI:
		return svc_rdbi(s, req, len, rsp, rsp_max);
	case UDS_SID_SA:
		return svc_sa(s, req, len, rsp, now_ms);
	case UDS_SID_WDBI:
		return svc_wdbi(s, req, len, rsp);
	case UDS_SID_RC:
		return svc_rc(s, req, len, rsp, now_ms);
	case UDS_SID_RD:
		return svc_rd(s, req, len, rsp);
	case UDS_SID_TD:
		return svc_td(s, req, len, rsp);
	case UDS_SID_RTE:
		return svc_rte(s, req, len, rsp, now_ms);
	case UDS_SID_TP:
		return svc_tp(s, req, len, rsp);
	default:
		return nrc(s, rsp, req[0], UDS_NRC_SNS);
	}
}

void uds_server_tick(struct uds_server *s, uint32_t now_ms)
{
	lockout_update(s, now_ms);
	if (s->job == UDS_JOB_NONE && s->session != UDS_SESSION_DEFAULT &&
	    (now_ms - s->last_rx_ms) >= s->cfg.s3_ms) {
		s->n_s3_timeouts++;
		set_session(s, UDS_SESSION_DEFAULT);
	}
}

enum uds_reset_type uds_server_take_reset(struct uds_server *s)
{
	const enum uds_reset_type r = s->reset_pending;

	s->reset_pending = UDS_RESET_NONE;
	return r;
}
