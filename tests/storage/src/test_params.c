/*
 * Parameter store (settings + NVS on the params partition) and the event
 * monitor in app/src/storage.c.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/kvss/nvs.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/ztest.h>

#include "common.h"
#include "storage.h"

extern struct mc_ctrl_status ff_fake_status;

static void assert_params_equal(const struct motor_params *a, const struct motor_params *b)
{
	zassert_equal(a->node_id, b->node_id);
	zassert_equal(a->i_max, b->i_max);
	zassert_equal(a->speed_bw_hz, b->speed_bw_hz);
	zassert_equal(a->speed_sp_weight, b->speed_sp_weight);
}

struct evt_list {
	uint32_t n;
	uint8_t type[64];
	struct storage_evt e[64];
};

static int collect(const struct evlog_record *rec, void *arg)
{
	struct evt_list *l = arg;

	if (l->n < ARRAY_SIZE(l->type) && rec->len == STORAGE_EVT_SIZE) {
		l->type[l->n] = rec->type;
		storage_evt_decode(rec->data, &l->e[l->n]);
		l->n++;
	}
	return 0;
}

/*
 * Runs first (ztest orders tests by name). The suite setup filled the
 * settings partition with random bytes, as left by another application:
 * without recovery NVS refuses to mount (-EDEADLK) and no parameter could
 * ever be saved.
 */
ZTEST(params, test_a_garbage_settings_partition_is_recovered)
{
	struct motor_params p, d;
	struct storage_info i;
	struct evt_list l = {0};

	zassert_ok(storage_init());
	storage_params_get(&p);
	storage_params_default(&d);
	assert_params_equal(&p, &d);
	zassert_equal(d.node_id, CONFIG_MOTOR_NODE_ID);
	storage_get_info(&i);
	zassert_false(i.params_from_flash);
	zassert_equal(i.settings_err, 0);
	zassert_equal(i.params_src, STORAGE_PARAMS_NONE);
	zassert_true(i.log_ok);

	zassert_equal(storage_log_walk(collect, &l), 2);
	zassert_equal(l.type[0], STORAGE_EVT_BOOT);
	zassert_equal(l.type[1], STORAGE_EVT_PARAMS_DEFAULT);

	/* the recovered (empty) store accepts a save and reloads it */
	p.node_id = 7;
	zassert_ok(storage_params_save(&p));
	zassert_ok(storage_init());
	storage_params_get(&p);
	zassert_equal(p.node_id, 7);
}

ZTEST(params, test_b_save_survives_reboot)
{
	struct motor_params p;
	struct storage_info i;
	struct evt_list l = {0};

	storage_params_get(&p);
	p.node_id = 42;
	p.i_max = 1.2f;
	p.speed_bw_hz = 8.0f;
	p.speed_sp_weight = 0.25f;
	zassert_ok(storage_params_save(&p));

	/* reboot: RAM copy back to defaults, then reload from flash */
	zassert_ok(storage_init());
	struct motor_params q;

	storage_params_get(&q);
	assert_params_equal(&p, &q);
	storage_get_info(&i);
	zassert_true(i.params_from_flash);
	zassert_equal(i.params_src, STORAGE_PARAMS_LOADED);

	struct mc_ctrl_cfg cfg;

	mc_ctrl_default_cfg(&cfg);
	storage_params_apply(&q, &cfg);
	zassert_equal(cfg.i_max, 1.2f);
	zassert_equal(cfg.speed_bw_hz, 8.0f);
	zassert_equal(cfg.speed_sp_weight, 0.25f);

	/* boot, default, boot, saved, boot (event log survived the reboots) */
	zassert_true(storage_log_walk(collect, &l) >= 4);
	zassert_equal(l.type[l.n - 2], STORAGE_EVT_PARAMS_SAVED);
	zassert_equal(l.type[l.n - 1], STORAGE_EVT_BOOT);
}

ZTEST(params, test_c_out_of_range_is_rejected)
{
	struct motor_params p, q;

	storage_params_get(&p);
	q = p;
	q.i_max = 2.0f;
	zassert_equal(storage_params_save(&q), -EINVAL);
	q = p;
	q.node_id = 0;
	zassert_equal(storage_params_save(&q), -EINVAL);
	q = p;
	q.speed_sp_weight = NAN;
	zassert_equal(storage_params_save(&q), -EINVAL);
	q = p;
	q.speed_bw_hz = 30.0f;
	zassert_equal(storage_params_save(&q), -EINVAL);

	storage_params_get(&q);
	assert_params_equal(&p, &q);
}

/* The on-flash layout of struct params_blob in app/src/storage.c. */
static void make_blob(uint8_t *b, uint16_t version, uint8_t node, float imax, float bw, float w)
{
	memset(b, 0, STORAGE_PARAMS_BLOB_SIZE);
	sys_put_le16(version, &b[0]);
	sys_put_le16(STORAGE_PARAMS_BLOB_SIZE, &b[2]);
	b[4] = node;
	memcpy(&b[8], &imax, 4);
	memcpy(&b[12], &bw, 4);
	memcpy(&b[16], &w, 4);
	sys_put_le32(crc32_ieee(b, 20), &b[20]);
}

static void assert_defaults_after_reboot(enum storage_params_src why)
{
	struct motor_params p, d;
	struct storage_info i;
	struct evt_list l = {0};

	zassert_ok(storage_init());
	storage_params_get(&p);
	storage_params_default(&d);
	assert_params_equal(&p, &d);
	storage_get_info(&i);
	zassert_false(i.params_from_flash);
	zassert_equal(i.params_src, why, "src %d", i.params_src);
	zassert_true(storage_log_walk(collect, &l) >= 2);
	zassert_equal(l.type[l.n - 2], STORAGE_EVT_BOOT);
	zassert_equal(l.type[l.n - 1], STORAGE_EVT_PARAMS_DEFAULT);
}

ZTEST(params, test_d1_stored_bit_error_is_caught_by_crc)
{
	const struct flash_area *fa;
	struct motor_params p = {
		.node_id = 99, .i_max = 0.777f, .speed_bw_hz = 7.5f, .speed_sp_weight = 0.3f,
	};
	uint8_t blob[STORAGE_PARAMS_BLOB_SIZE];
	uint8_t *hit = NULL;

	zassert_ok(storage_params_save(&p));

	/* find the stored blob in the simulated flash */
	make_blob(blob, MOTOR_PARAMS_VERSION, 99, 0.777f, 7.5f, 0.3f);
	zassert_ok(flash_area_open(DT_PARTITION_ID(DT_CHOSEN(zephyr_settings_partition)), &fa));
	uint8_t *const base = ff_mem() + fa->fa_off;

	for (size_t k = 0; k + sizeof(blob) <= fa->fa_size; k++) {
		if (memcmp(&base[k], blob, sizeof(blob)) == 0) {
			zassert_is_null(hit, "blob stored twice");
			hit = &base[k];
		}
	}
	zassert_not_null(hit);

	/* one bit of i_max: still a valid, in-range float (0.777 +- 1 ulp),
	 * which the range check alone would accept
	 */
	hit[8] ^= 0x01U;
	float v;

	memcpy(&v, &hit[8], sizeof(v));
	zassert_true(v != 0.777f && v > 0.7f && v < 0.8f);
	assert_defaults_after_reboot(STORAGE_PARAMS_BAD_CRC);
}

ZTEST(params, test_d2_stored_out_of_range_values_are_rejected)
{
	uint8_t blob[STORAGE_PARAMS_BLOB_SIZE];

	/* intact blob (CRC fine) but i_max 5 A is outside 0.1..1.5 A */
	make_blob(blob, MOTOR_PARAMS_VERSION, 3, 5.0f, 7.5f, 0.3f);
	zassert_ok(settings_save_one("motor/params", blob, sizeof(blob)));
	assert_defaults_after_reboot(STORAGE_PARAMS_OUT_OF_RANGE);
}

ZTEST(params, test_d3_unknown_layout_falls_back_to_defaults)
{
	uint8_t blob[STORAGE_PARAMS_BLOB_SIZE];

	/* a blob from a hypothetical newer firmware: version 2, same size,
	 * valid CRC, so only the version check rejects it
	 */
	make_blob(blob, MOTOR_PARAMS_VERSION + 1U, 3, 1.0f, 7.5f, 0.3f);
	zassert_ok(settings_save_one("motor/params", blob, sizeof(blob)));
	assert_defaults_after_reboot(STORAGE_PARAMS_BAD_VERSION);

	/* a truncated blob */
	make_blob(blob, MOTOR_PARAMS_VERSION, 3, 1.0f, 7.5f, 0.3f);
	zassert_ok(settings_save_one("motor/params", blob, 7));
	assert_defaults_after_reboot(STORAGE_PARAMS_BAD_SIZE);

	/* and a valid one is accepted again */
	zassert_ok(settings_save_one("motor/params", blob, sizeof(blob)));
	zassert_ok(storage_init());
	struct storage_info i;
	struct motor_params p;

	storage_get_info(&i);
	zassert_equal(i.params_src, STORAGE_PARAMS_LOADED);
	storage_params_get(&p);
	zassert_equal(p.node_id, 3);
	zassert_equal(p.i_max, 1.0f);
}

ZTEST(params, test_e_monitor_logs_fault_edges)
{
	struct evt_list l = {0};

	memset(&ff_fake_status, 0, sizeof(ff_fake_status));
	storage_monitor_start();
	k_sleep(K_MSEC(50));

	ff_fake_status.faults = MC_FAULT_OVERCURRENT;
	ff_fake_status.speed_rpm = 87.5f;
	ff_fake_status.i_hat = 2.125f;
	ff_fake_status.vm = 12.0f;
	ff_fake_status.mode = MC_MODE_VOLTAGE;
	ff_fake_status.state = MC_STATE_FAULT;
	k_sleep(K_MSEC(50));
	/* a second bit while the first is latched: another event */
	ff_fake_status.faults |= MC_FAULT_STALL;
	k_sleep(K_MSEC(50));
	memset(&ff_fake_status, 0, sizeof(ff_fake_status));
	k_sleep(K_MSEC(50));

	zassert_true(storage_log_walk(collect, &l) >= 3);
	const uint32_t n = l.n;

	zassert_equal(l.type[n - 3], STORAGE_EVT_FAULT);
	zassert_equal(l.e[n - 3].faults, MC_FAULT_OVERCURRENT);
	zassert_equal(l.e[n - 3].speed_drpm, 875);
	zassert_equal(l.e[n - 3].current_ma, 2125);
	zassert_equal(l.e[n - 3].vm_mv, 12000);
	zassert_equal(l.e[n - 3].mode, MC_MODE_VOLTAGE);
	zassert_equal(l.e[n - 3].state, MC_STATE_FAULT);
	zassert_equal(l.type[n - 2], STORAGE_EVT_FAULT);
	zassert_equal(l.e[n - 2].faults, MC_FAULT_OVERCURRENT | MC_FAULT_STALL);
	zassert_equal(l.type[n - 1], STORAGE_EVT_FAULT_CLEAR);
	zassert_true(l.e[n - 1].uptime_ms > l.e[n - 3].uptime_ms);
}

/* Flash cost of a parameter save (settings + NVS), counted at the driver. */
ZTEST(params, test_f_save_flash_cost)
{
	const struct flash_area *fa;
	struct motor_params p;
	const uint32_t saves = 200U;
	uint32_t er0 = 0U, er = 0U, prog0 = 0U, prog = 0U;

	zassert_ok(flash_area_open(DT_PARTITION_ID(DT_CHOSEN(zephyr_settings_partition)), &fa));
	const uint32_t pages = (uint32_t)fa->fa_size / 2048U;

	for (uint32_t k = 0; k < pages; k++) {
		er0 += ff_page_erases(fa->fa_off + k * 2048U);
		prog0 += ff_page_bytes_programmed(fa->fa_off + k * 2048U);
	}
	storage_params_get(&p);

	for (uint32_t i = 0; i < saves; i++) {
		p.i_max = 0.5f + 0.001f * (float)i;
		zassert_ok(storage_params_save(&p));
	}
	for (uint32_t k = 0; k < pages; k++) {
		er += ff_page_erases(fa->fa_off + k * 2048U);
		prog += ff_page_bytes_programmed(fa->fa_off + k * 2048U);
	}
	er -= er0;
	prog -= prog0;

	TC_PRINT("METRIC params_partition_pages %u\n", pages);
	TC_PRINT("METRIC params_saves %u\n", saves);
	TC_PRINT("METRIC params_settings_bytes_programmed %u\n", prog);
	TC_PRINT("METRIC params_settings_page_erases %u\n", er);
	zassert_true(er > 0U && er < saves);

	zassert_ok(storage_init());
	struct motor_params q;

	storage_params_get(&q);
	zassert_equal(q.i_max, p.i_max);
}

/*
 * The other tests "reboot" with storage_init(), but settings_subsys_init()
 * mounts NVS only once per process, so they reload through the NVS
 * instance that is already mounted. Here a second NVS instance is mounted
 * on the settings partition, as after a reset, once the saves above have
 * gone through NVS garbage collection: it must mount without writing and
 * find the last saved blob intact.
 */
ZTEST(params, test_g_fresh_nvs_mount_finds_last_save)
{
	const struct flash_area *fa;
	static struct nvs_fs fs;
	struct motor_params p;
	uint8_t blob[STORAGE_PARAMS_BLOB_SIZE];
	uint8_t exp[STORAGE_PARAMS_BLOB_SIZE];
	char name[32];
	uint16_t id;

	storage_params_get(&p);
	zassert_ok(flash_area_open(DT_PARTITION_ID(DT_CHOSEN(zephyr_settings_partition)), &fa));
	fs = (struct nvs_fs){
		.flash_device = flash_area_get_device(fa),
		.offset = fa->fa_off,
		.sector_size = 2048U,
		.sector_count = (uint16_t)(fa->fa_size / 2048U),
	};
	const uint32_t prog0 = ff_bytes_programmed();

	zassert_ok(nvs_mount(&fs));
	zassert_equal(ff_bytes_programmed(), prog0, "mount wrote to flash");

	/* settings-NVS keeps each name at an id above NVS_NAMECNT_ID (0x8000)
	 * and its value at that id + NVS_NAME_ID_OFFSET (0x4000)
	 */
	for (id = 0x8001U; id < 0x8010U; id++) {
		const ssize_t n = nvs_read(&fs, id, name, sizeof(name) - 1U);

		if (n > 0) {
			name[MIN((size_t)n, sizeof(name) - 1U)] = '\0';
			if (strcmp(name, "motor/params") == 0) {
				break;
			}
		}
	}
	zassert_true(id < 0x8010U, "settings name not found");
	zassert_equal(nvs_read(&fs, id + 0x4000U, blob, sizeof(blob)), (ssize_t)sizeof(blob));
	make_blob(exp, MOTOR_PARAMS_VERSION, p.node_id, p.i_max, p.speed_bw_hz,
		  p.speed_sp_weight);
	zassert_mem_equal(blob, exp, sizeof(blob));
}

static void *suite_setup(void)
{
	const struct flash_area *fa;

	ff_init();
	ff_power_on();
	/* start from blank partitions (other suites use the event log, and
	 * the simulated flash may be a file kept from an earlier run)
	 */
	zassert_ok(flash_area_open(EVLOG_ID, &fa));
	zassert_ok(flash_area_erase(fa, 0, EVLOG_SIZE));
	zassert_ok(flash_area_open(DT_PARTITION_ID(DT_CHOSEN(zephyr_settings_partition)), &fa));
	zassert_ok(flash_area_erase(fa, 0, fa->fa_size));
	ff_srand(0x5E771265U);
	for (size_t k = 0; k < fa->fa_size; k++) {
		ff_mem()[fa->fa_off + k] = (uint8_t)ff_rand();
	}
	return NULL;
}

ZTEST_SUITE(params, NULL, suite_setup, NULL, NULL, NULL);
