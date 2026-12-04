// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import yaps.core.bus.CanBusProfile;

/** Supported FRC drivetrain vendor profiles with default CAN bus and odometry timing. */
public enum DrivetrainVendorProfile {

  /** Yet Another Software Suite (YAGSL/YAMS) swerve configuration on standard CAN bus. */
  YASS_SWERVE(CanBusProfile.ROBORIO_CAN, 250.0),

  /** CTRE Phoenix swerve configuration on CANivore CAN FD bus. */
  PHOENIX_SWERVE(CanBusProfile.CANIVORE_FD, 250.0),

  /** REV Robotics SPARK swerve configuration on standard CAN bus. */
  REV_SWERVE(CanBusProfile.ROBORIO_CAN, 100.0);

  private final CanBusProfile defaultCanBus;
  private final double defaultOdometryHz;

  DrivetrainVendorProfile(final CanBusProfile defaultCanBus, final double defaultOdometryHz) {
    this.defaultCanBus = defaultCanBus;
    this.defaultOdometryHz = defaultOdometryHz;
  }

  /**
   * Returns the default CAN bus profile associated with this vendor stack.
   *
   * @return default CAN bus profile
   */
  public CanBusProfile defaultCanBus() {
    return defaultCanBus;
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
