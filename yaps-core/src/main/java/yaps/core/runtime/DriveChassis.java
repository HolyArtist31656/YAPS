// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import yaps.core.config.RobotSimulationConfig;
import yaps.core.nativebridge.BodyMassProperties;

/**
 * What {@link SwerveDriveModel} needs to know about the robot it pushes.
 *
 * <p>MuJoCo applies a wrench at the center of mass of the body it acts on. That is the robot's
 * center of mass only if the robot has no mechanism bodies.
 *
 * @param massKilograms mass of the whole robot
 * @param centerOfMassX body-frame X of the whole robot's center of mass
 * @param centerOfMassY body-frame Y of that center
 * @param centerOfMassHeightMeters height of the whole robot's center of mass above the carpet
 * @param originHeightMeters height of the body origin above the carpet with the wheels on it
 * @param wrenchPointX body-frame X of the point where MuJoCo applies the drive wrench
 * @param wrenchPointY body-frame Y of that point
 * @param wrenchPointZ body-frame Z of that point
 * @param wheelRadiusMeters radius of the wheel contact spheres
 */
@SuppressWarnings("deprecation") // The engine still uses RobotSimulationConfig.
record DriveChassis(
    double massKilograms,
    double centerOfMassX,
    double centerOfMassY,
    double centerOfMassHeightMeters,
    double originHeightMeters,
    double wrenchPointX,
    double wrenchPointY,
    double wrenchPointZ,
    double wheelRadiusMeters) {

  /**
   * Describes the chassis written by {@link ArenaMjcf}.
   *
   * @param tank whether it has the wheels of a tank drive, which follow the configured radius
   */
  static DriveChassis builtIn(final RobotSimulationConfig config, final boolean tank) {
    return new DriveChassis(
        config.chassisMassKilograms(),
        0.0,
        0.0,
        config.centerOfMassHeightMeters(),
        ArenaMjcf.RESTING_HEIGHT_METERS,
        0.0,
        0.0,
        config.centerOfMassHeightMeters() - ArenaMjcf.RESTING_HEIGHT_METERS,
        tank ? config.wheelRadiusMeters() : ArenaMjcf.WHEEL_RADIUS);
  }

  /** Describes a custom robot from the mass properties of its root body. */
  static DriveChassis of(
      final RobotSimulationConfig config,
      final BodyMassProperties mass,
      final double originHeightMeters) {
    return new DriveChassis(
        mass.totalMassKilograms(),
        mass.totalCenterXMeters(),
        mass.totalCenterYMeters(),
        originHeightMeters + mass.totalCenterZMeters(),
        originHeightMeters,
        mass.ownCenterXMeters(),
        mass.ownCenterYMeters(),
        mass.ownCenterZMeters(),
        config.wheelRadiusMeters());
  }
}
