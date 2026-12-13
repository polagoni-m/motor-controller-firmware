/*
 * CAN message set (classic CAN, 11-bit IDs, 500 kbit/s, little-endian).
 * The ID layout borrows the CANopen idea of "function code + node id" but
 * this is not a CANopen implementation.
 *
 *   ID            name       dir          DLC  rate
 *   0x200 + node  CMD        host -> node   8  >= 10 Hz while active
 *   0x180 + node  TELEM      node -> host   8  100 Hz
 *   0x700 + node  HEARTBEAT  node -> host   8  10 Hz
 *
 * CMD:  [0] mode, [1] flags (bit0 = clear faults), [2..3] int16 setpoint,
 *       [4..5] reserved (0), [6] rolling counter, [7] CRC-8/SAE-J1850 of [0..6]
 *       setpoint scaling: SPEED 0.1 rpm (output shaft), CURRENT 1 mA,
 *       VOLTAGE 0.01 % duty; DISABLE/BRAKE ignore it.
 * TELEM: [0..1] int16 speed 0.1 rpm, [2..3] int16 current 1 mA,
 *       [4..5] uint16 VM 1 mV, [6] mode, [7] fault bits
 * HEARTBEAT: [0] state, [1] fault bits, [2..5] uint32 uptime ms,
 *       [6] accepted command count (mod 256), [7] rolling counter
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MOTORCTL_CANPROTO_H_
#define MOTORCTL_CANPROTO_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MC_CAN_BITRATE 500000U

#define MC_CAN_ID_CMD_BASE 0x200U
#define MC_CAN_ID_TELEM_BASE 0x180U
#define MC_CAN_ID_HB_BASE 0x700U
#define MC_CAN_NODE_MAX 0x7FU

#define MC_CAN_SPEED_SCALE 10.0f    /**< counts per rpm */
#define MC_CAN_CURRENT_SCALE 1000.0f /**< counts per A */
#define MC_CAN_DUTY_SCALE 10000.0f  /**< counts per 1.0 duty */
#define MC_CAN_VM_SCALE 1000.0f     /**< counts per V */

/** Library-local frame type (kept free of any RTOS headers). */
struct mc_can_frame {
	uint32_t id;
	uint8_t dlc;
	uint8_t data[8];
};

/** Control modes (also used by the application). */
enum mc_mode {
	MC_MODE_DISABLED = 0, /**< bridge in coast */
	MC_MODE_SPEED = 1,
	MC_MODE_CURRENT = 2,
	MC_MODE_VOLTAGE = 3,  /**< open-loop duty, for bring-up */
	MC_MODE_BRAKE = 4,
	MC_MODE_COUNT
};

enum mc_node_state {
	MC_STATE_INIT = 0,
	MC_STATE_READY = 1,
	MC_STATE_RUNNING = 2,
	MC_STATE_FAULT = 3,
};

#define MC_CMD_FLAG_CLEAR_FAULTS 0x01U

struct mc_cmd {
	enum mc_mode mode;
	uint8_t flags;
	float setpoint; /**< rpm, A, or duty depending on mode */
	uint8_t counter;
};

struct mc_telem {
	float speed_rpm;
	float current_a;
	float vm_v;
	uint8_t mode;
	uint8_t faults;
};

struct mc_heartbeat {
	uint8_t state;
	uint8_t faults;
	uint32_t uptime_ms;
	uint8_t cmd_count;
	uint8_t counter;
};

/** Limits enforced when decoding a command. */
struct mc_can_limits {
	float max_speed_rpm;
	float max_current_a;
	float max_duty;
};

enum mc_can_err {
	MC_CAN_OK = 0,
	MC_CAN_ERR_ID = -1,
	MC_CAN_ERR_DLC = -2,
	MC_CAN_ERR_CRC = -3,
	MC_CAN_ERR_MODE = -4,
	MC_CAN_ERR_RANGE = -5,
	MC_CAN_ERR_RESERVED = -6,
};

/** CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF). */
uint8_t mc_crc8_j1850(const uint8_t *data, uint32_t len);

/** Encode a command (setpoint saturates to the int16 range). */
void mc_can_encode_cmd(uint8_t node, const struct mc_cmd *cmd, struct mc_can_frame *f);
enum mc_can_err mc_can_decode_cmd(uint8_t node, const struct mc_can_frame *f,
				  const struct mc_can_limits *lim, struct mc_cmd *cmd);

void mc_can_encode_telem(uint8_t node, const struct mc_telem *t, struct mc_can_frame *f);
enum mc_can_err mc_can_decode_telem(uint8_t node, const struct mc_can_frame *f,
				    struct mc_telem *t);

void mc_can_encode_heartbeat(uint8_t node, const struct mc_heartbeat *h,
			     struct mc_can_frame *f);
enum mc_can_err mc_can_decode_heartbeat(uint8_t node, const struct mc_can_frame *f,
					struct mc_heartbeat *h);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTL_CANPROTO_H_ */
