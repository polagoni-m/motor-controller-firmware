/*
 * Byte layout of the Motor Service characteristics (see docs/ble.md).
 * Plain C, no Bluetooth or RTOS calls, so the encoding is unit-tested on
 * native_sim and shared by the firmware and the bsim tester.
 *
 * All multi-byte fields are little-endian.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_BLE_CODEC_H_
#define APP_BLE_CODEC_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 128-bit UUIDs 4d43xxxx-7a2f-4e8b-9c1d-6d6f746f7201, xxxx = enum ble_mcs_id
 * (use with BT_UUID_128_ENCODE).
 */
#define BLE_MCS_UUID_W32(id) (0x4d430000U + (id))
#define BLE_MCS_UUID_W1 0x7a2f
#define BLE_MCS_UUID_W2 0x4e8b
#define BLE_MCS_UUID_W3 0x9c1d
#define BLE_MCS_UUID_W48 0x6d6f746f7201ULL

enum ble_mcs_id {
	BLE_MCS_ID_SERVICE = 0x0000,
	BLE_MCS_ID_TELEMETRY = 0x0001,
	BLE_MCS_ID_CONTROL = 0x0002,
	BLE_MCS_ID_NODE_ID = 0x0010,
	BLE_MCS_ID_I_MAX = 0x0011,
	BLE_MCS_ID_SPEED_BW = 0x0012,
	BLE_MCS_ID_SP_WEIGHT = 0x0013,
	BLE_MCS_ID_STREAM = 0x0020,
};

/* ---- telemetry (notify, read) ---- */

#define BLE_TELEM_SIZE 19U
#define BLE_TEMP_UNKNOWN INT16_MIN

struct ble_telem {
	uint16_t seq;        /**< +1 per sample produced, also when not sent */
	uint32_t t_us;       /**< sample time [us], wraps */
	int16_t speed_drpm;  /**< output speed [0.1 rpm] */
	int16_t current_ma;  /**< armature current estimate [mA] */
	uint16_t vm_mv;      /**< supply voltage [mV] */
	int16_t temp_cdeg;   /**< MCU die temperature [0.01 degC], BLE_TEMP_UNKNOWN if none */
	uint8_t faults;      /**< latched fault bits (as CAN TELEM) */
	uint8_t mode;
	uint8_t state;
	uint16_t dropped;    /**< samples not sent (stack out of buffers), wraps like seq */
};

void ble_telem_encode(const struct ble_telem *t, uint8_t out[BLE_TELEM_SIZE]);
int ble_telem_decode(const uint8_t *buf, size_t len, struct ble_telem *t);

/** Already-scaled value to a 16-bit field, rounded and saturated (NaN -> 0). */
int16_t ble_sat16(float v);
uint16_t ble_satu16(float v);

/* ---- parameters (read; write needs an authenticated LESC link) ---- */

enum ble_param {
	BLE_PARAM_NODE_ID = 0,   /**< u8, 1..127 */
	BLE_PARAM_I_MAX,         /**< u16, mA, 100..1500 */
	BLE_PARAM_SPEED_BW,      /**< u16, 0.01 Hz, 200..1500 */
	BLE_PARAM_SP_WEIGHT,     /**< u16, 0.001, 0..1000 */
	BLE_PARAM_COUNT
};

/** The same four values as struct motor_params (app/src/storage.h). */
struct ble_param_values {
	uint8_t node_id;
	float i_max;
	float speed_bw_hz;
	float speed_sp_weight;
};

enum ble_codec_err {
	BLE_CODEC_OK = 0,
	BLE_CODEC_ERR_LEN = -1,     /**< wrong value length */
	BLE_CODEC_ERR_OFFSET = -2,  /**< non-zero write offset */
	BLE_CODEC_ERR_OPCODE = -3,  /**< unknown control opcode */
	BLE_CODEC_ERR_RANGE = -4,   /**< control argument out of range */
};

/** Size of the value of @p id on the air (0 for an unknown id). */
size_t ble_param_size(enum ble_param id);

/** Encode the field @p id of @p v; returns the number of bytes written. */
size_t ble_param_encode(enum ble_param id, const struct ble_param_values *v, uint8_t *out);

/** Decode a write to @p id into @p v (other fields unchanged).
 *  Range checks against the stored limits are left to the caller
 *  (storage_params_valid()); only the length and offset are checked here.
 */
int ble_param_decode(enum ble_param id, const uint8_t *buf, size_t len, size_t offset,
		     struct ble_param_values *v);

/* ---- control point (write; needs an authenticated LESC link) ---- */

enum ble_ctl_op {
	BLE_CTL_SET_SPEED = 0x01,     /**< i16 setpoint [0.1 rpm] */
	BLE_CTL_STOP = 0x02,          /**< coast */
	BLE_CTL_CLEAR_FAULTS = 0x03,
	BLE_CTL_TELEM_PERIOD = 0x04,  /**< u16 period [ms], 10..1000 */
};

#define BLE_TELEM_PERIOD_MIN_MS 10U
#define BLE_TELEM_PERIOD_MAX_MS 1000U

struct ble_ctl_cmd {
	enum ble_ctl_op op;
	int32_t arg;  /**< speed in 0.1 rpm or period in ms */
};

int ble_ctl_decode(const uint8_t *buf, size_t len, struct ble_ctl_cmd *cmd);

/* ---- throughput stream (notify): u32 sequence + test pattern ---- */

#define BLE_STREAM_HDR 4U

/** Fill @p len bytes (>= BLE_STREAM_HDR): sequence, then a pattern derived from it. */
void ble_stream_fill(uint32_t seq, uint8_t *buf, size_t len);

/** Check a received stream PDU; returns its sequence, or -1 if it is too
 *  short or the pattern does not match.
 */
int64_t ble_stream_check(const uint8_t *buf, size_t len);

#endif /* APP_BLE_CODEC_H_ */
