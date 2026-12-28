/*
 * Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
 *
 * SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
 *
 * AETHERION-GENERATED-ESTIMATOR-CODE
 * Generated file. Do not edit; change the generator and regenerate.
 * Generator: Aetherion generate_ekf_c, commit 16e4339f793f6647a2e19807dc1a9aaf48a9a548
 * CppADCodeGen: 2.5.0
 * Configuration: nav-baro-gnss-mag19, left-invariant, with covariance reset, GNSS updates relinearised, hash 0x1e66518a95f456f1
 * Not to be committed to, installed from or released with the Aetherion
 * repository.
 */

#ifndef HEMERION_EKF_H
#define HEMERION_EKF_H

/* Configuration descriptor (the hash input):
 *   aetherion.estimation/1
 *   group=SE2(3)
 *   error=left-invariant
 *   covariance=square-root
 *   transition=closed-form
 *   reset=full
 *   gnss_update=relinearised
 *   frame=LCI
 *   block=nav_core,9,rad[3],m/s[3],m[3],LCI,strapdown
 *   block=gyro_bias,3,rad/s[3],body,random_walk
 *   block=accel_bias,3,m/s^2[3],body,random_walk
 *   block=baro_bias,1,m[1],none,random_walk
 *   block=mag_bias,3,uT[3],body,random_walk
 *   meas=gnss_position,3,nav_core
 *   meas=gnss_velocity,3,nav_core
 *   meas=barometer,1,nav_core+baro_bias
 *   meas=magnetometer,3,nav_core+mag_bias
 */
#define HEMERION_EKF_CONFIG_NAME "nav-baro-gnss-mag19"
#define HEMERION_EKF_CONFIG_HASH 0x1e66518a95f456f1ULL
#define HEMERION_EKF_CONFIG_HASH_STRING "0x1e66518a95f456f1"
#define HEMERION_EKF_ERROR_CONVENTION "left-invariant"
#define HEMERION_EKF_ERROR_CONVENTION_RIGHT_INVARIANT 0
#define HEMERION_EKF_COVARIANCE_RESET 1
#define HEMERION_EKF_GNSS_UPDATE_RELINEARISED 1
#define HEMERION_EKF_ERROR_DIM 19
#define HEMERION_EKF_NOISE_DIM 16

/* Error-state blocks, in canonical order: offset and dimension in the error vector. */
#define HEMERION_EKF_BLOCK_NAV_CORE_OFFSET 0
#define HEMERION_EKF_BLOCK_NAV_CORE_DIM 9
#define HEMERION_EKF_BLOCK_GYRO_BIAS_OFFSET 9
#define HEMERION_EKF_BLOCK_GYRO_BIAS_DIM 3
#define HEMERION_EKF_BLOCK_ACCEL_BIAS_OFFSET 12
#define HEMERION_EKF_BLOCK_ACCEL_BIAS_DIM 3
#define HEMERION_EKF_BLOCK_BARO_BIAS_OFFSET 15
#define HEMERION_EKF_BLOCK_BARO_BIAS_DIM 1
#define HEMERION_EKF_BLOCK_MAG_BIAS_OFFSET 16
#define HEMERION_EKF_BLOCK_MAG_BIAS_DIM 3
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
#define HEMERION_EKF_NOISE_MAG_BIAS_WALK_OFFSET 13

/* Packed nominal state. Matrices are row-major everywhere. */
#define HEMERION_EKF_STATE_DIM 25
#define HEMERION_EKF_STATE_ATTITUDE 0
#define HEMERION_EKF_STATE_VELOCITY 9
#define HEMERION_EKF_STATE_POSITION 12
#define HEMERION_EKF_STATE_GYRO_BIAS 15
#define HEMERION_EKF_STATE_ACCEL_BIAS 18
#define HEMERION_EKF_STATE_BARO_BIAS 21
#define HEMERION_EKF_STATE_MAG_BIAS 22

/* Packed LCI frame: ECI position of the origin (3), rotation LCI -> ECI (3 x 3). */
#define HEMERION_EKF_FRAME_DIM 12
#define HEMERION_EKF_FRAME_ORIGIN 0
#define HEMERION_EKF_FRAME_ROTATION 3

#define HEMERION_EKF_PROPAGATE_N_IN 44
#define HEMERION_EKF_PROPAGATE_N_OUT 25
#define HEMERION_EKF_PROPAGATE_N_TMP 18
#define HEMERION_EKF_PROPAGATE_IN_STATE 0
#define HEMERION_EKF_PROPAGATE_IN_GYRO 25
#define HEMERION_EKF_PROPAGATE_IN_ACCEL 28
#define HEMERION_EKF_PROPAGATE_IN_DT 31
#define HEMERION_EKF_PROPAGATE_IN_FRAME 32
#define HEMERION_EKF_PROPAGATE_OUT_STATE 0

#define HEMERION_EKF_TRANSITION_N_IN 60
#define HEMERION_EKF_TRANSITION_N_OUT 722
#define HEMERION_EKF_TRANSITION_N_TMP 60
#define HEMERION_EKF_TRANSITION_IN_STATE 0
#define HEMERION_EKF_TRANSITION_IN_GYRO 25
#define HEMERION_EKF_TRANSITION_IN_ACCEL 28
#define HEMERION_EKF_TRANSITION_IN_DT 31
#define HEMERION_EKF_TRANSITION_IN_FRAME 32
#define HEMERION_EKF_TRANSITION_IN_QC_DIAG 44
#define HEMERION_EKF_TRANSITION_OUT_PHI 0
#define HEMERION_EKF_TRANSITION_OUT_QD 361

#define HEMERION_EKF_GNSS_POSITION_N_IN 37
#define HEMERION_EKF_GNSS_POSITION_N_OUT 69
#define HEMERION_EKF_GNSS_POSITION_N_TMP 3
#define HEMERION_EKF_GNSS_POSITION_IN_STATE 0
#define HEMERION_EKF_GNSS_POSITION_IN_Y 25
#define HEMERION_EKF_GNSS_POSITION_IN_MEAS_COV 28
#define HEMERION_EKF_GNSS_POSITION_OUT_Z 0
#define HEMERION_EKF_GNSS_POSITION_OUT_H 3
#define HEMERION_EKF_GNSS_POSITION_OUT_R 60

#define HEMERION_EKF_GNSS_VELOCITY_N_IN 37
#define HEMERION_EKF_GNSS_VELOCITY_N_OUT 69
#define HEMERION_EKF_GNSS_VELOCITY_N_TMP 3
#define HEMERION_EKF_GNSS_VELOCITY_IN_STATE 0
#define HEMERION_EKF_GNSS_VELOCITY_IN_Y 25
#define HEMERION_EKF_GNSS_VELOCITY_IN_MEAS_COV 28
#define HEMERION_EKF_GNSS_VELOCITY_OUT_Z 0
#define HEMERION_EKF_GNSS_VELOCITY_OUT_H 3
#define HEMERION_EKF_GNSS_VELOCITY_OUT_R 60

#define HEMERION_EKF_BAROMETER_N_IN 39
#define HEMERION_EKF_BAROMETER_N_OUT 21
#define HEMERION_EKF_BAROMETER_N_TMP 6
#define HEMERION_EKF_BAROMETER_IN_STATE 0
#define HEMERION_EKF_BAROMETER_IN_Y 25
#define HEMERION_EKF_BAROMETER_IN_MEAS_SIGMA 26
#define HEMERION_EKF_BAROMETER_IN_FRAME 27
#define HEMERION_EKF_BAROMETER_OUT_Z 0
#define HEMERION_EKF_BAROMETER_OUT_H 1
#define HEMERION_EKF_BAROMETER_OUT_R 20

#define HEMERION_EKF_MAGNETOMETER_N_IN 32
#define HEMERION_EKF_MAGNETOMETER_N_OUT 69
#define HEMERION_EKF_MAGNETOMETER_N_TMP 0
#define HEMERION_EKF_MAGNETOMETER_IN_STATE 0
#define HEMERION_EKF_MAGNETOMETER_IN_Y 25
#define HEMERION_EKF_MAGNETOMETER_IN_REF_FIELD 28
#define HEMERION_EKF_MAGNETOMETER_IN_MEAS_SIGMA 31
#define HEMERION_EKF_MAGNETOMETER_OUT_Z 0
#define HEMERION_EKF_MAGNETOMETER_OUT_H 3
#define HEMERION_EKF_MAGNETOMETER_OUT_R 60

#define HEMERION_EKF_RETRACT_N_IN 44
#define HEMERION_EKF_RETRACT_N_OUT 25
#define HEMERION_EKF_RETRACT_N_TMP 14
#define HEMERION_EKF_RETRACT_IN_STATE 0
#define HEMERION_EKF_RETRACT_IN_DELTA 25
#define HEMERION_EKF_RETRACT_OUT_STATE 0

#define HEMERION_EKF_COVARIANCE_RESET_N_IN 19
#define HEMERION_EKF_COVARIANCE_RESET_N_OUT 361
#define HEMERION_EKF_COVARIANCE_RESET_N_TMP 35
#define HEMERION_EKF_COVARIANCE_RESET_IN_DELTA 0
#define HEMERION_EKF_COVARIANCE_RESET_OUT_J 0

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
void hemerion_ekf_magnetometer(const double* x, double* y);
void hemerion_ekf_retract(const double* x, double* y);
void hemerion_ekf_covariance_reset(const double* x, double* y);

#ifdef __cplusplus
}
#endif

#endif /* HEMERION_EKF_H */
