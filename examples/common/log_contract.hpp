// ------------------------------------------------------------------------------
// Project: Hemerion Copyright (c) 2026, Onur Tuncer, PhD, Istanbul Technical University
//
// SPDX-License-Identifier: GPL-3.0-only License-Filename: LICENSE
// ------------------------------------------------------------------------------

/// @file log_contract.hpp
/// @brief The names the co-simulation examples write and Aetherion's replay
/// reads: the sensor-log headers and the run-configuration keys it needs
/// (sensor fusion step 2).
///
/// Aetherion does not depend on Hemerion. It replays the logs these examples
/// write and binds their columns **by name** (its
/// `Aetherion/Estimation/LogContract.h`), so a renamed column here does not
/// fail to compile anywhere -- it fails a replay, on someone else's machine,
/// later. Every name that crosses that boundary is therefore written from this
/// one header, by both flight computers and all three hosts, and
/// `tests/unit/test_log_contract.cpp` pins it against the names Aetherion
/// requires. `scripts/check_log_contract.py` checks the same thing against a
/// real `LogContract.h` and against the logs of a finished run.
///
/// The headers are whole lines, not column lists assembled at run time, so
/// what a test reads here is byte for byte what reaches the file.

#pragma once

#include <string_view>

/// @namespace hemerion::examples::log_contract
/// @brief Names shared between the examples' log writers and their readers.
namespace hemerion::examples::log_contract
{

/// `gps_fixes.csv`, one row per decoded NAV-PVT epoch, fix or not.
///
/// `nominal_time_s` is the fix's validity time, (`fix_index` - 1) times the
/// fix period. `altitude_m` is NAV-PVT `height`, above the ellipsoid. The NED
/// velocity and its accuracy were appended rather than placed beside speed
/// and course, so a reader that indexes by position still finds the old
/// columns where they were.
inline constexpr std::string_view kGpsHeader = "fix_index,nominal_time_s,host_time_s,latitude_deg,longitude_deg,"
                                               "altitude_m,ground_speed_mps,course_deg,"
                                               "horizontal_accuracy_m,vertical_accuracy_m,num_satellites,fix_type,vel_"
                                               "north_mps,vel_east_mps,vel_down_mps,"
                                               "speed_accuracy_mps";

/// `imu_samples.csv`, one row per decoded IMU frame.
inline constexpr std::string_view kImuHeader = "sample_index,part_time_s,host_time_s,accel_x_mps2,accel_y_mps2,accel_z_"
                                               "mps2,gyro_x_rad_s,gyro_y_rad_s,"
                                               "gyro_z_rad_s";

/// `baro_samples.csv`, one row per BMP390 conversion read. `part_time_s` is
/// SENSORTIME, which wraps every 512 s.
inline constexpr std::string_view kBaroHeader = "sample_index,part_time_s,host_time_s,pressure_pa,temperature_c";

/// @name Run-configuration sidecar keys (`<truth stem>.config`)
/// The ones Aetherion requires. `lat0_deg`/`lon0_deg`/`alt0_ft` place the
/// launch-centred inertial frame's origin; the rocket host, which takes its
/// pad height in metres, writes `alt0_ft` beside its own `alt0_m`.
/// @{
inline constexpr std::string_view kLat0Key = "lat0_deg";
inline constexpr std::string_view kLon0Key = "lon0_deg";
inline constexpr std::string_view kAlt0FtKey = "alt0_ft";
inline constexpr std::string_view kGpsLatencyKey = "gps_latency_s";
inline constexpr std::string_view kRealtimeFactorKey = "realtime_factor";
/// @}

/// @name Initial truth state (sensor fusion step 10, a stand-in)
/// Hemerion's own keys, not part of Aetherion's contract: the plant state at
/// the start of the run, which the F-16 host appends to the sidecar and the
/// flight computer initialises its navigation filter from. It stands in for
/// the alignment step 11 brings -- until then the filter is told where it
/// starts and how it is pointing. Geodetic position, NED velocity relative to
/// the Earth, ZYX Euler angles body -> NED. Heading in particular comes from
/// here and never from the GNSS course.
/// @{
inline constexpr std::string_view kInitTimeKey = "init_time_s";
inline constexpr std::string_view kInitLatKey = "init_lat_deg";
inline constexpr std::string_view kInitLonKey = "init_lon_deg";
inline constexpr std::string_view kInitAltKey = "init_alt_m";
inline constexpr std::string_view kInitVNorthKey = "init_v_north_m_s";
inline constexpr std::string_view kInitVEastKey = "init_v_east_m_s";
inline constexpr std::string_view kInitVDownKey = "init_v_down_m_s";
inline constexpr std::string_view kInitYawKey = "init_yaw_rad";
inline constexpr std::string_view kInitPitchKey = "init_pitch_rad";
inline constexpr std::string_view kInitRollKey = "init_roll_rad";
/// @}

/// `nav_estimate.csv`, the flight computer's navigation estimate after each
/// IMU sample, as it stood then (a later rewind does not rewrite it). State
/// in the launch-centred inertial frame: attitude R_LB row-major, inertial
/// velocity and position, then the gyro, accelerometer,
/// barometer and magnetometer biases.
/// The sigmas are the filter's own, in physical coordinates: world-frame
/// attitude error, velocity, position, then the bias blocks.
inline constexpr std::string_view kNavEstimateHeader = "t_s,r00,r01,r02,r10,r11,r12,r20,r21,r22,v_x_m_s,v_y_m_s,v_z_m_"
                                                       "s,p_x_m,p_y_m,p_z_m,"
                                                       "bg_x_rad_s,bg_y_rad_s,bg_z_rad_s,ba_x_m_s2,ba_y_m_s2,ba_z_m_s2,"
                                                       "b_baro_m,b_mag_x_ut,b_mag_y_ut,b_mag_z_ut,"
                                                       "sig_att_x_rad,sig_att_y_rad,sig_att_z_rad,sig_v_x_m_s,sig_v_y_"
                                                       "m_s,sig_v_z_m_s,sig_p_x_m,sig_p_y_m,sig_p_z_m,"
                                                       "sig_bg_x_rad_s,sig_bg_y_rad_s,sig_bg_z_rad_s,sig_ba_x_m_s2,sig_"
                                                       "ba_y_m_s2,sig_ba_z_m_s2,sig_b_baro_m,sig_b_mag_x_ut,sig_b_mag_"
                                                       "y_ut,sig_b_mag_z_ut";

/// `nav_updates.csv`, one row per measurement update, in the order the
/// filter first applied them. `applied_at_s` minus `t_s` is how late the
/// measurement was; `replayed_intervals` is the IMU intervals re-run for it.
/// A row with `applied` and `rejected` both 0 was stopped by the innovation gate; its `nis` is the figure that
/// exceeded the limit.
inline constexpr std::string_view kNavUpdatesHeader = "t_s,applied_at_s,kind,applied,rejected,nis,replayed_intervals";

}  // namespace hemerion::examples::log_contract
