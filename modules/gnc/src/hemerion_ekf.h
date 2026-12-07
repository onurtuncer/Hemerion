/*
 * Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
 *
 * SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
 *
 * AETHERION-GENERATED-ESTIMATOR-CODE
 * Generated file. Do not edit; change the generator and regenerate.
 * Generator: Aetherion generate_ekf_c, commit eb787c237c9a843131cdfef074f4dac96b9af1dc
 * CppADCodeGen: 2.5.0
 * Configuration: nav-baro-gnss16, right-invariant, hash 0x9eb76d407a6991d9
 * Not to be committed to, installed from or released with the Aetherion
 * repository.
 */

#ifndef HEMERION_EKF_H
#define HEMERION_EKF_H

/* Configuration descriptor (the hash input):
 *   aetherion.estimation/1
 *   group=SE2(3)
 *   error=right-invariant
 *   covariance=square-root
 *   frame=LCI
 *   block=nav_core,9,rad[3],m/s[3],m[3],LCI,strapdown
 *   block=gyro_bias,3,rad/s[3],body,random_walk
 *   block=accel_bias,3,m/s^2[3],body,random_walk
 *   block=baro_bias,1,m[1],none,random_walk
 *   meas=gnss_position,3,nav_core
 *   meas=gnss_velocity,3,nav_core
 *   meas=barometer,1,nav_core+baro_bias
 */
#define HEMERION_EKF_CONFIG_NAME "nav-baro-gnss16"
#define HEMERION_EKF_CONFIG_HASH 0x9eb76d407a6991d9ULL
#define HEMERION_EKF_CONFIG_HASH_STRING "0x9eb76d407a6991d9"
#define HEMERION_EKF_ERROR_CONVENTION "right-invariant"
#define HEMERION_EKF_ERROR_CONVENTION_RIGHT_INVARIANT 1
#define HEMERION_EKF_ERROR_DIM 16
#define HEMERION_EKF_NOISE_DIM 13

/* Error-state blocks, in canonical order: offset and dimension in the error vector. */
#define HEMERION_EKF_BLOCK_NAV_CORE_OFFSET 0
#define HEMERION_EKF_BLOCK_NAV_CORE_DIM 9
#define HEMERION_EKF_BLOCK_GYRO_BIAS_OFFSET 9
#define HEMERION_EKF_BLOCK_GYRO_BIAS_DIM 3
#define HEMERION_EKF_BLOCK_ACCEL_BIAS_OFFSET 12
#define HEMERION_EKF_BLOCK_ACCEL_BIAS_DIM 3
#define HEMERION_EKF_BLOCK_BARO_BIAS_OFFSET 15
#define HEMERION_EKF_BLOCK_BARO_BIAS_DIM 1
/* Navigation core: phi (rad), nu (m/s), rho (m), 3 each. */
#define HEMERION_EKF_ERROR_ATTITUDE 0
#define HEMERION_EKF_ERROR_VELOCITY 3
#define HEMERION_EKF_ERROR_POSITION 6

/* Process-noise vector (qc_diag is the diagonal of its PSD matrix). */
#define HEMERION_EKF_NOISE_GYRO_OFFSET 0
#define HEMERION_EKF_NOISE_ACCEL_OFFSET 3
#define HEMERION_EKF_NOISE_GYRO_BIAS_WALK_OFFSET 6
#define HEMERION_EKF_NOISE_ACCEL_BIAS_WALK_OFFSET 9
#define HEMERION_EKF_NOISE_BARO_BIAS_WALK_OFFSET 12

/* Packed nominal state. Matrices are row-major everywhere. */
#define HEMERION_EKF_STATE_DIM 22
#define HEMERION_EKF_STATE_ATTITUDE 0
#define HEMERION_EKF_STATE_VELOCITY 9
#define HEMERION_EKF_STATE_POSITION 12
#define HEMERION_EKF_STATE_GYRO_BIAS 15
#define HEMERION_EKF_STATE_ACCEL_BIAS 18
#define HEMERION_EKF_STATE_BARO_BIAS 21

/* Packed LCI frame: ECI position of the origin (3), rotation LCI -> ECI (3 x 3). */
#define HEMERION_EKF_FRAME_DIM 12
#define HEMERION_EKF_FRAME_ORIGIN 0
#define HEMERION_EKF_FRAME_ROTATION 3

#define HEMERION_EKF_PROPAGATE_N_IN 41
#define HEMERION_EKF_PROPAGATE_N_OUT 22
#define HEMERION_EKF_PROPAGATE_N_TMP 18
#define HEMERION_EKF_PROPAGATE_IN_STATE 0
#define HEMERION_EKF_PROPAGATE_IN_GYRO 22
#define HEMERION_EKF_PROPAGATE_IN_ACCEL 25
#define HEMERION_EKF_PROPAGATE_IN_DT 28
#define HEMERION_EKF_PROPAGATE_IN_FRAME 29
#define HEMERION_EKF_PROPAGATE_OUT_STATE 0

#define HEMERION_EKF_TRANSITION_N_IN 54
#define HEMERION_EKF_TRANSITION_N_OUT 512
#define HEMERION_EKF_TRANSITION_N_TMP 95
#define HEMERION_EKF_TRANSITION_IN_STATE 0
#define HEMERION_EKF_TRANSITION_IN_GYRO 22
#define HEMERION_EKF_TRANSITION_IN_ACCEL 25
#define HEMERION_EKF_TRANSITION_IN_DT 28
#define HEMERION_EKF_TRANSITION_IN_FRAME 29
#define HEMERION_EKF_TRANSITION_IN_QC_DIAG 41
#define HEMERION_EKF_TRANSITION_OUT_PHI 0
#define HEMERION_EKF_TRANSITION_OUT_QD 256

#define HEMERION_EKF_GNSS_POSITION_N_IN 34
#define HEMERION_EKF_GNSS_POSITION_N_OUT 60
#define HEMERION_EKF_GNSS_POSITION_N_TMP 0
#define HEMERION_EKF_GNSS_POSITION_IN_STATE 0
#define HEMERION_EKF_GNSS_POSITION_IN_Y 22
#define HEMERION_EKF_GNSS_POSITION_IN_MEAS_COV 25
#define HEMERION_EKF_GNSS_POSITION_OUT_Z 0
#define HEMERION_EKF_GNSS_POSITION_OUT_H 3
#define HEMERION_EKF_GNSS_POSITION_OUT_R 51

#define HEMERION_EKF_GNSS_VELOCITY_N_IN 34
#define HEMERION_EKF_GNSS_VELOCITY_N_OUT 60
#define HEMERION_EKF_GNSS_VELOCITY_N_TMP 0
#define HEMERION_EKF_GNSS_VELOCITY_IN_STATE 0
#define HEMERION_EKF_GNSS_VELOCITY_IN_Y 22
#define HEMERION_EKF_GNSS_VELOCITY_IN_MEAS_COV 25
#define HEMERION_EKF_GNSS_VELOCITY_OUT_Z 0
#define HEMERION_EKF_GNSS_VELOCITY_OUT_H 3
#define HEMERION_EKF_GNSS_VELOCITY_OUT_R 51

#define HEMERION_EKF_BAROMETER_N_IN 36
#define HEMERION_EKF_BAROMETER_N_OUT 18
#define HEMERION_EKF_BAROMETER_N_TMP 6
#define HEMERION_EKF_BAROMETER_IN_STATE 0
#define HEMERION_EKF_BAROMETER_IN_Y 22
#define HEMERION_EKF_BAROMETER_IN_MEAS_SIGMA 23
#define HEMERION_EKF_BAROMETER_IN_FRAME 24
#define HEMERION_EKF_BAROMETER_OUT_Z 0
#define HEMERION_EKF_BAROMETER_OUT_H 1
#define HEMERION_EKF_BAROMETER_OUT_R 17

#define HEMERION_EKF_RETRACT_N_IN 38
#define HEMERION_EKF_RETRACT_N_OUT 22
#define HEMERION_EKF_RETRACT_N_TMP 21
#define HEMERION_EKF_RETRACT_IN_STATE 0
#define HEMERION_EKF_RETRACT_IN_DELTA 22
#define HEMERION_EKF_RETRACT_OUT_STATE 0

/* Each function reads x[0 .. N_IN) and writes y[0 .. N_OUT); x and y must not overlap.
 * N_TMP doubles of automatic storage are used by the function. */
#ifdef __cplusplus
extern "C" {
#endif

void hemerion_ekf_propagate(const double* x, double* y);
void hemerion_ekf_transition(const double* x, double* y);
void hemerion_ekf_gnss_position(const double* x, double* y);
void hemerion_ekf_gnss_velocity(const double* x, double* y);
void hemerion_ekf_barometer(const double* x, double* y);
void hemerion_ekf_retract(const double* x, double* y);

#ifdef __cplusplus
}
#endif

#endif /* HEMERION_EKF_H */
