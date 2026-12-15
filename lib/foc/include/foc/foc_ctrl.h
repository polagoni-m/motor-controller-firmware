/*
 * Field-oriented control of a 3-phase PMSM / BLDC: d/q current PI loops
 * with decoupling and anti-windup, speed PI, SVPWM, encoder angle with
 * alignment calibration, sensorless extended-EMF observer with I-f
 * start-up and handover, and protection (over-current, bus voltage,
 * encoder loss, stall, start-up failure).
 *
 * Portable C11, no RTOS calls, single precision float. The application
 * calls
 *   foc_ctrl_fast_step()  at the current-loop rate (default 20 kHz)
 *   foc_ctrl_speed_step() every speed_div fast steps (default 2 kHz)
 * and serialises access from other contexts.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef FOC_CTRL_H_
#define FOC_CTRL_H_

#include <stdbool.h>
#include <stdint.h>

#include "foc/foc_math.h"
#include "foc/foc_observer.h"
#include "motorctl/pi.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Nominal motor model used for gain design, decoupling and the observer. */
struct foc_motor {
	float rs;       /**< phase resistance [Ohm] */
	float ld, lq;   /**< [H] */
	float lambda;   /**< PM flux linkage, phase peak [V s/rad electrical] */
	float pp;       /**< pole pairs */
	float j;        /**< inertia [kg m^2] */
	float b;        /**< viscous friction [N m s/rad] */
};

enum foc_mode {
	FOC_MODE_DISABLED = 0,
	FOC_MODE_CURRENT, /**< id / iq references [A] */
	FOC_MODE_SPEED,   /**< mechanical speed reference [rpm] */
	FOC_MODE_VOLTAGE, /**< open-loop vd / vq at the current angle (bring-up) */
};

enum foc_state {
	FOC_ST_INIT = 0,  /**< current-sense offset calibration, outputs off */
	FOC_ST_READY,     /**< outputs off, waiting for a command */
	FOC_ST_ALIGN,     /**< encoder offset calibration (d-axis current) */
	FOC_ST_STARTUP,   /**< sensorless I-f start-up */
	FOC_ST_RUN,
	FOC_ST_FAULT,     /**< outputs off until the faults are cleared */
};

/** Angle source selected by configuration. */
enum foc_angle_src {
	FOC_SRC_ENCODER = 0, /**< encoder everywhere (observer runs alongside) */
	FOC_SRC_HYBRID,      /**< encoder at low speed, observer above handover */
	FOC_SRC_SENSORLESS,  /**< I-f start-up, then observer */
};

/** Angle actually used by the current loop. */
enum foc_angle_used {
	FOC_USED_NONE = 0,
	FOC_USED_FORCED,   /**< alignment / open-loop angle */
	FOC_USED_ENCODER,
	FOC_USED_OBSERVER,
};

/* latched fault bits */
#define FOC_FAULT_OC      0x01U /**< phase over-current */
#define FOC_FAULT_OV      0x02U /**< DC bus over-voltage */
#define FOC_FAULT_UV      0x04U /**< DC bus under-voltage */
#define FOC_FAULT_ENC     0x08U /**< encoder lost and no usable observer */
#define FOC_FAULT_STALL   0x10U /**< current at the limit, no rotation */
#define FOC_FAULT_STARTUP 0x20U /**< observer did not lock during I-f */
#define FOC_FAULT_OBS     0x40U /**< running on the observer and it lost lock */
/* warning bits (no stop) */
#define FOC_WARN_ENC_FALLBACK 0x01U /**< encoder lost, running on the observer */

struct foc_cfg {
	struct foc_motor motor;
	float ts;              /**< current-loop period [s] */
	uint16_t speed_div;    /**< speed loop every speed_div fast steps */

	/* current loop */
	float current_bw_hz;   /**< design crossover (pole-zero cancellation) */
	bool decouple;         /**< cross-coupling and back-EMF feed-forward */
	float m_max;           /**< voltage limit as a fraction of vdc / sqrt3 */
	float delay_comp;      /**< angle advance for the PWM output [samples] */
	float i_max;           /**< current vector limit [A] */

	/* speed loop */
	float speed_bw_hz;
	float speed_zero_ratio; /**< PI zero = crossover / ratio */
	float speed_b;          /**< setpoint weight (2-DOF) */
	float speed_k_aw;       /**< back-calculation gain [1/s]; 0 = ki/kp */
	float speed_slew_rpm_s; /**< reference slew limit; 0 = step */
	float speed_max_rpm;

	/* sensing */
	float i_lsb_a;          /**< phase current per ADC count [A] */
	uint16_t adc_mid;       /**< nominal zero-current code */
	float vdc_lsb_v;        /**< DC bus per ADC count [V] */
	uint16_t calib_samples;
	uint32_t enc_cpr;       /**< encoder counts per mechanical rev */
	float enc_pll_hz;

	/* alignment (encoder offset) */
	float align_current;    /**< [A] */
	float align_time_s;     /**< total, two steps (90 deg, then 0 deg) */
	float align_damping;    /**< iq per rad/s of encoder speed [A s/rad] */

	/* observer and handover */
	struct foc_obs_cfg obs;
	float deadtime_frac;    /**< dead time / PWM period (observer voltage, compensation) */
	bool deadtime_comp;     /**< add the dead-time loss back to the duties */
	float hybrid_up_rpm;    /**< encoder -> observer above this speed */
	float hybrid_down_rpm;  /**< observer -> encoder below this speed */

	/* sensorless start-up (I-f) */
	float if_current;       /**< [A] */
	float if_accel_rpm_s;
	float if_handover_rpm;
	float if_fail_rpm;      /**< no lock by this speed: STARTUP fault */
	float handover_id_ramp_s;
	float handover_slew_rpm_s; /**< reference slew after the handover */

	/* protection */
	float i_trip;           /**< phase over-current trip [A]; an ADC code at a rail trips too */
	float vdc_min, vdc_max;
	bool enc_fallback;      /**< on encoder loss continue on the observer if valid */
	float enc_frozen_s;     /**< encoder count unchanged while the observer sees speed */
	float enc_frozen_counts; /**< counts the observer says the encoder missed: lost */
	float enc_stuck_s;      /**< no count for this long while |iq_ref| >= enc_stuck_i: lost */
	float enc_stuck_i;      /**< [A] torque current that must move the rotor within enc_stuck_s */
	float enc_mismatch_rad; /**< |theta_enc - theta_obs| limit */
	float enc_mismatch_s;
	float stall_time_s;     /**< |iq_ref| at the limit with speed below stall_rpm */
	float stall_rpm;

	enum foc_angle_src src;
};

/** Gains as designed from the bandwidth targets. */
struct foc_gains {
	float kp_d, ki_d;  /**< [V/A], [V/(A s)] */
	float kp_q, ki_q;
	float kp_w, ki_w;  /**< [A/(rad/s)], [A/rad] (mechanical speed) */
};

struct foc_in {
	uint16_t ia_raw, ib_raw, vdc_raw;
	uint32_t enc_raw;  /**< free-running 16-bit counter value */
};

struct foc_out {
	float da, db, dc;
	bool enable;       /**< false: all six switches off */
};

struct foc_status {
	enum foc_mode mode;
	enum foc_state state;
	enum foc_angle_src src;
	enum foc_angle_used used;
	uint8_t faults;
	uint8_t warnings;
	float rpm_ref, rpm;        /**< mechanical, used speed estimate */
	float id_ref, iq_ref, id, iq;
	float vd, vq, vdc;
	float m;                   /**< modulation index (1.0 = linear limit) */
	float theta;               /**< angle used for Park [rad elec] */
	float theta_enc, theta_obs;
	float obs_err_enc;         /**< wrap(theta_obs - theta_enc) [rad] */
	float rpm_enc, rpm_obs;
	bool obs_locked, enc_calibrated;
	float ia, ib, ic;
	uint32_t ticks;
	uint32_t ovm_count;        /**< samples with the request outside the hexagon */
	uint32_t vlim_count;       /**< samples with the dq voltage limited */
};

struct foc_ctrl {
	struct foc_cfg cfg;
	struct foc_gains g;
	struct mc_pi pi_d, pi_q, pi_w;
	struct foc_obs obs;
	struct foc_pll enc_pll;

	enum foc_mode mode;
	enum foc_state state;
	enum foc_angle_used used;
	uint8_t faults, warnings;
	bool enc_lost;

	/* sensing */
	uint32_t cal_n;
	uint32_t cal_sum_a, cal_sum_b;
	float off_a, off_b;
	float ia, ib, ic, vdc;
	bool adc_rail;
	struct foc_ab i_ab;
	struct foc_dq i_dq;

	/* encoder */
	bool enc_init;
	uint16_t enc_last;
	int32_t enc_pos;          /**< counts modulo cpr */
	int32_t enc_off;
	bool enc_cal;
	float theta_enc;
	uint32_t enc_still;       /**< fast steps without a count change */
	float enc_missed;         /**< counts expected from the observer speed since the last change */
	uint32_t stuck_n;         /**< speed steps at high |iq_ref| without an encoder count */
	int32_t stuck_pos;        /**< encoder position when that window started */
	uint32_t mismatch_n;

	/* references and outputs */
	float sp_a, sp_b;         /**< setpoints by mode */
	float rpm_ramp;           /**< slewed speed reference */
	bool handover_ramp;       /**< post-handover reference ramp active */
	float id_ref, iq_ref;
	float id_ramp_step;
	struct foc_dq v_dq;
	float m;
	float theta;              /**< angle used for this sample */
	float omega_e;            /**< speed used for decoupling [rad/s elec] */
	float duty_hist[2][3];    /**< duties commanded 1 and 2 samples ago */
	bool en_hist[2];
	struct foc_ab i_prev_ab;

	/* sequencing */
	uint32_t st_n;            /**< samples in the current state */
	float theta_if, omega_if;
	int8_t dir;
	uint32_t stall_n;         /**< speed steps in the stall condition */

	uint32_t ticks;
	uint32_t ovm_count, vlim_count;
	struct foc_out out;
};

/** Defaults for the generic 18 V class PMSM in docs/foc.md. */
void foc_default_cfg(struct foc_cfg *cfg);

/** Gains from the motor model and bandwidth targets. */
void foc_design(const struct foc_cfg *cfg, struct foc_gains *g);

void foc_ctrl_init(struct foc_ctrl *c, const struct foc_cfg *cfg);

/** Current-loop step: sample -> protect -> angle -> control -> SVPWM. */
void foc_ctrl_fast_step(struct foc_ctrl *c, const struct foc_in *in, struct foc_out *out);

/** Speed-loop step (call when foc_ctrl_speed_due() after a fast step). */
void foc_ctrl_speed_step(struct foc_ctrl *c);

static inline bool foc_ctrl_speed_due(const struct foc_ctrl *c)
{
	return (c->ticks % c->cfg.speed_div) == 0U;
}

enum foc_cmd_result {
	FOC_CMD_OK = 0,
	FOC_CMD_ERR_FAULT = -1,
	FOC_CMD_ERR_RANGE = -2,
	FOC_CMD_ERR_STATE = -3,
};

/**
 * Command a mode. Setpoints: CURRENT a = id, b = iq [A]; SPEED a = rpm;
 * VOLTAGE a = vd, b = vq [V]. Starting from READY runs the alignment
 * (encoder / hybrid, first start only) or the I-f start-up (sensorless).
 */
enum foc_cmd_result foc_ctrl_command(struct foc_ctrl *c, enum foc_mode mode, float a, float b);

/** Clear latched faults (only with the outputs off). @return faults left */
uint8_t foc_ctrl_clear_faults(struct foc_ctrl *c);

/** Change the angle source (only with the outputs off). */
int foc_ctrl_set_source(struct foc_ctrl *c, enum foc_angle_src src);

void foc_ctrl_get_status(const struct foc_ctrl *c, struct foc_status *s);

const char *foc_state_name(enum foc_state st);
const char *foc_used_name(enum foc_angle_used u);

static inline float foc_rpm_to_rad_s(float rpm)
{
	return rpm * (FOC_TWO_PI / 60.0f);
}

static inline float foc_rad_s_to_rpm(float w)
{
	return w * (60.0f / FOC_TWO_PI);
}

#ifdef __cplusplus
}
#endif

#endif /* FOC_CTRL_H_ */
