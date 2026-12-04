// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

/**
 * Reusable zero-allocation output container for tire-carpet contact forces and azimuth scrub torque
 * in the swerve wheel's local contact frame.
 */
public final class TireForceResult {

  private double longitudinalForceNewtons;
  private double lateralForceNewtons;
  private double scrubTorqueNm;
  private boolean slipping;

  /** Creates a zeroed tire force result container. */
  public TireForceResult() {}

  /**
   * Overwrites all fields in place without allocating memory.
   *
   * @param longitudinalForceNewtons tangential force along wheel heading in newtons
   * @param lateralForceNewtons tangential force perpendicular to wheel heading in newtons
   * @param scrubTorqueNm resisting azimuth scrub moment in N*m
   * @param slipping {@code true} if the contact patch exceeded static adhesion
   */
  public void set(
      final double longitudinalForceNewtons,
      final double lateralForceNewtons,
      final double scrubTorqueNm,
      final boolean slipping) {
    this.longitudinalForceNewtons = longitudinalForceNewtons;
    this.lateralForceNewtons = lateralForceNewtons;
    this.scrubTorqueNm = scrubTorqueNm;
    this.slipping = slipping;
  }

  /** Resets all forces and torques to zero (for example, during wheel lift-off). */
  public void clear() {
    this.longitudinalForceNewtons = 0.0;
    this.lateralForceNewtons = 0.0;
    this.scrubTorqueNm = 0.0;
    this.slipping = false;
  }

  /**
   * Returns longitudinal tire traction force along wheel heading in newtons.
   *
   * @return longitudinal force in newtons
   */
  public double longitudinalForceNewtons() {
    return longitudinalForceNewtons;
  }

  /**
   * Returns lateral tire traction force perpendicular to wheel heading in newtons.
   *
   * @return lateral force in newtons
   */
  public double lateralForceNewtons() {
    return lateralForceNewtons;
  }

  /**
   * Returns resisting steering scrub torque about the wheel azimuth axis in N*m.
   *
   * @return scrub torque in N*m
   */
  public double scrubTorqueNm() {
    return scrubTorqueNm;
  }

  /**
   * Returns whether the contact patch is currently sliding beyond static adhesion.
   *
   * @return {@code true} if slipping
   */
  public boolean isSlipping() {
    return slipping;
  }
}
