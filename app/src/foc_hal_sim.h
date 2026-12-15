/*
 * native_sim FOC backend: ground truth and fault injection for tests.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_FOC_HAL_SIM_H_
#define APP_FOC_HAL_SIM_H_

#include <stdbool.h>

#include "plant/pmsm.h"

struct foc_sim_truth {
	double t;
	double theta_e;   /**< true electrical angle [0, 2 pi) */
	double rpm;       /**< mechanical speed */
	double id, iq;    /**< true dq currents [A] */
	double ia, ib, ic;
	double te;        /**< electromagnetic torque [N m] */
	double vdc;
	double tau_load;
	bool open;        /**< gates off and currents extinguished */
};

void foc_sim_get_truth(struct foc_sim_truth *t);
void foc_sim_set_load(double tau_nm);
void foc_sim_set_locked(bool locked);
void foc_sim_set_vbat(double v);
/** Source (battery) voltage of the plant [V]. */
double foc_sim_vbat(void);
void foc_sim_set_encoder_frozen(bool frozen);

/** Re-initialise the plant (NULL = defaults); call with the outputs off. */
void foc_sim_reset(const struct pmsm_params *p);

#endif /* APP_FOC_HAL_SIM_H_ */
