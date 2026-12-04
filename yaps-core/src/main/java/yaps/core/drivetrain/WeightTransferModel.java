// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

import java.util.Objects;

/**
 * 3D center-of-gravity normal-load weight transfer calculator for a four-module FRC swerve chassis
 * in the WPILib NWU frame (+X forward, +Y left, +Z up).
 *
 * @param massKilograms total robot mass including battery and bumpers in kg
 * @param centerOfGravityHeightMeters vertical CG height above carpet in meters
 * @param wheelbaseMeters longitudinal axle spacing between front and rear modules in meters
 * @param trackWidthMeters lateral spacing between left and right modules in meters
 * @param gravityMetersPerSecondSquared gravity magnitude (default 9.80665 m/s^2)
 */
public record WeightTransferModel(
    double massKilograms,
    double centerOfGravityHeightMeters,
    double wheelbaseMeters,
    double trackWidthMeters,
    double gravityMetersPerSecondSquared) {

  /** Index of the Front-Left swerve module in output arrays. */
  public static final int FRONT_LEFT = 0;

  /** Index of the Front-Right swerve module in output arrays. */
  public static final int FRONT_RIGHT = 1;

  /** Index of the Back-Left swerve module in output arrays. */
  public static final int BACK_LEFT = 2;

  /** Index of the Back-Right swerve module in output arrays. */
  public static final int BACK_RIGHT = 3;

  /** Validates chassis geometry and mass parameters fail-closed. */
  public WeightTransferModel {
    requirePositive("massKilograms", massKilograms);
    requirePositive("centerOfGravityHeightMeters", centerOfGravityHeightMeters);
    requirePositive("wheelbaseMeters", wheelbaseMeters);
    requirePositive("trackWidthMeters", trackWidthMeters);
    requirePositive("gravityMetersPerSecondSquared", gravityMetersPerSecondSquared);
  }

  /**
   * Computes per-module vertical normal loads {@code [FL, FR, BL, BR]} in newtons without heap
   * allocation, clamping lifted wheels cleanly to zero.
   *
   * @param longitudinalAccelMpsSq robot-frame forward acceleration (+X) in m/s^2
   * @param lateralAccelMpsSq robot-frame leftward acceleration (+Y) in m/s^2
   * @param outNormalForcesNewtons length-4 array receiving {@code [FL, FR, BL, BR]} normal loads
   * @return {@code true} if at least one wheel lifted off the carpet (tipping regime)
   */
  public boolean computeNormalForces(
      final double longitudinalAccelMpsSq,
      final double lateralAccelMpsSq,
      final double[] outNormalForcesNewtons) {
    Objects.requireNonNull(outNormalForcesNewtons, "outNormalForcesNewtons");
    if (outNormalForcesNewtons.length < 4) {
      throw new IllegalArgumentException("outNormalForcesNewtons must have length >= 4");
    }
    if (!Double.isFinite(longitudinalAccelMpsSq) || !Double.isFinite(lateralAccelMpsSq)) {
      throw new IllegalArgumentException("Accelerations must be finite");
    }

    final double staticCornerLoad = 0.25 * massKilograms * gravityMetersPerSecondSquared;
    // Accelerating forward (+ax) unloads front wheels and loads rear wheels.
    final double deltaLongPerCorner =
        0.5
            * (massKilograms * longitudinalAccelMpsSq * centerOfGravityHeightMeters)
            / wheelbaseMeters;
    // Accelerating left (+ay) unloads left wheels and loads right wheels.
    final double deltaLatPerCorner =
        0.5 * (massKilograms * lateralAccelMpsSq * centerOfGravityHeightMeters) / trackWidthMeters;

    final double rawFl = staticCornerLoad - deltaLongPerCorner - deltaLatPerCorner;
    final double rawFr = staticCornerLoad - deltaLongPerCorner + deltaLatPerCorner;
    final double rawBl = staticCornerLoad + deltaLongPerCorner - deltaLatPerCorner;
    final double rawBr = staticCornerLoad + deltaLongPerCorner + deltaLatPerCorner;

    final boolean lifted = rawFl <= 0.0 || rawFr <= 0.0 || rawBl <= 0.0 || rawBr <= 0.0;
    outNormalForcesNewtons[FRONT_LEFT] = StrictMath.max(0.0, rawFl);
    outNormalForcesNewtons[FRONT_RIGHT] = StrictMath.max(0.0, rawFr);
    outNormalForcesNewtons[BACK_LEFT] = StrictMath.max(0.0, rawBl);
    outNormalForcesNewtons[BACK_RIGHT] = StrictMath.max(0.0, rawBr);
    return lifted;
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
