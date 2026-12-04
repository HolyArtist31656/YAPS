// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

/**
 * Contract for deterministic, allocation-free tire-carpet contact force models evaluated at each
 * physics substep.
 */
public interface TireContactModel {

  /**
   * Evaluates tangential traction forces and steering scrub torque for a single swerve wheel.
   *
   * @param normalForceNewtons vertical contact load {@code F_z >= 0} in newtons
   * @param relativeLongitudinalMps patch slip speed {@code v_ground_x - omega * r_w} in m/s
   * @param relativeLateralMps lateral patch slip speed {@code v_ground_y} in m/s
   * @param rollingSpeedMps wheel center rolling speed magnitude in m/s (for scrub attenuation)
   * @param azimuthVelocityRps module steering angular velocity in rad/s
   * @param dtSeconds fixed physics substep duration in seconds
   * @param output pre-allocated output container overwritten in place
   */
  void computeContactForce(
      double normalForceNewtons,
      double relativeLongitudinalMps,
      double relativeLateralMps,
      double rollingSpeedMps,
      double azimuthVelocityRps,
      double dtSeconds,
      TireForceResult output);
}
