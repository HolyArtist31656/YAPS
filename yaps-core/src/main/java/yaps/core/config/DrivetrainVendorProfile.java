// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import yaps.core.bus.CanBusProfile;

/**
 * Supported FRC drivetrain vendor profiles with default CAN bus and odometry timing.
 *
 * @deprecated The profile only ever selected a CAN bus. Use {@link RobotSimConfig#withCanBus} with
 *     a {@link CanBusProfile}.
 */
@Deprecated
public enum DrivetrainVendorProfile {

  /** Yet Another Software Suite (YAGSL/YAMS) swerve configuration on standard CAN bus. */
  YASS_SWERVE(false, 250.0),

  /** CTRE Phoenix swerve configuration on CAN FD bus. */
  PHOENIX_SWERVE(true, 250.0),

  /** REV Robotics SPARK swerve configuration on standard CAN bus. */
  REV_SWERVE(false, 100.0);

  private final boolean usesCanFd;
  private final double defaultOdometryHz;

  DrivetrainVendorProfile(final boolean usesCanFd, final double defaultOdometryHz) {
    this.usesCanFd = usesCanFd;
    this.defaultOdometryHz = defaultOdometryHz;
  }

  /**
   * Returns the default CAN bus profile associated with this vendor stack.
   *
   * @return default CAN bus profile
   */
  public CanBusProfile defaultCanBus() {
    return usesCanFd ? CanBusProfile.CAN_FD_SYSTEMCORE : CanBusProfile.CAN_CLASSIC;
  }

  /**
   * Returns the default high-rate odometry sampling frequency in hertz.
   *
   * @return odometry update frequency in Hz
   */
  public double defaultOdometryHz() {
    return defaultOdometryHz;
  }
}
