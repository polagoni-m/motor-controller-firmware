/*
 * native_sim backend: extra hooks for scenarios and logging.
 *
 * Copyright (c) 2026 polagoni-m
 * SPDX-License-Identifier: MIT
 */
#ifndef APP_HAL_SIM_H_
#define APP_HAL_SIM_H_

#include <stdbool.h>

#include "plant/dc_motor.h"

/** Ground truth from the plant, for logging and test assertions. */
struct sim_truth {
	double t;
	double i;          /**< armature current [A] */
	double w;          /**< motor speed [rad/s] */
	double rpm_out;    /**< output speed [rpm] */
	double i_bus;      /**< supply current [A] */
	double v_term;     /**< terminal voltage [V] */
	double vm;
	double tau_load;
	bool itrip;
};

void sim_get_truth(struct sim_truth *t);
void sim_set_load(double tau_load_nm);
void sim_set_locked(bool locked);
void sim_set_vm(double vm);

/** Re-initialise the plant (call with the control loop stopped/idle). */
void sim_reset(const struct plant_params *p);

#endif /* APP_HAL_SIM_H_ */
