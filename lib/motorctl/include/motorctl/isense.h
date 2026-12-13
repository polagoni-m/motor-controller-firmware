/*
 * ADC scaling for the current-sense and supply-voltage inputs.
 *
 * Current sense chain on the dc-motor-driver board: 50 mOhm high-side shunt
 * in the VM supply line -> INA180A1 (20 V/V) -> 1 kOhm / 100 nF RC
 * (fc ~ 1.6 kHz) -> ADC. Transfer: 1.0 V per A of *supply* current.
 * The INA180 is unidirectional, so supply current flowing back into VM
 * (regeneration) reads as ~0 A.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef MOTORCTL_ISENSE_H_
#define MOTORCTL_ISENSE_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct mc_adc_cfg {
	float vref;          /**< ADC reference [V], 3.3 */
	uint16_t full_scale; /**< max raw code, 4095 for 12 bit */
};

struct mc_isense_cfg {
	struct mc_adc_cfg adc;
	float volts_per_amp;   /**< sense gain [V/A], 1.0 */
	uint16_t cal_samples;  /**< samples averaged for offset calibration */
	float max_offset_v;    /**< larger offsets are rejected as a fault */
};

enum mc_cal_status {
	MC_CAL_BUSY = 0,
	MC_CAL_DONE = 1,
	MC_CAL_FAIL = -1,
};

struct mc_isense {
	struct mc_isense_cfg cfg;
	float offset_v;
	uint32_t acc;
	uint16_t n;
	bool calibrated;
};

/** Raw ADC code -> volts. */
float mc_adc_to_volts(const struct mc_adc_cfg *adc, uint16_t raw);

void mc_isense_init(struct mc_isense *s, const struct mc_isense_cfg *cfg);

/** Start offset calibration. The bridge must be coasting (no current). */
void mc_isense_cal_begin(struct mc_isense *s);

/**
 * Add one zero-current sample.
 * @return MC_CAL_BUSY until cal_samples were collected, then MC_CAL_DONE,
 *         or MC_CAL_FAIL if the averaged offset exceeds max_offset_v
 *         (the previous offset is kept in that case).
 */
enum mc_cal_status mc_isense_cal_add(struct mc_isense *s, uint16_t raw);

/** Raw code -> current [A] with the calibrated offset removed. */
float mc_isense_amps(const struct mc_isense *s, uint16_t raw);

/** Supply voltage sense through a resistive divider. */
struct mc_vsense_cfg {
	struct mc_adc_cfg adc;
	float r_top;    /**< divider resistor from VM [Ohm] */
	float r_bottom; /**< divider resistor to GND [Ohm] */
};

/** Raw code -> VM [V]. */
float mc_vsense_volts(const struct mc_vsense_cfg *cfg, uint16_t raw);

#ifdef __cplusplus
}
#endif

#endif /* MOTORCTL_ISENSE_H_ */
