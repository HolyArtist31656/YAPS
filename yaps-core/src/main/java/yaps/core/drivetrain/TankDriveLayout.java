// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

/**
 * What sets a six-wheel tank drive apart from a swerve drive: its wheels stand in three pairs, and
 * the middle pair is a little lower.
 *
 * @param axleSpacingMeters distance from the middle axle to the front one, and to the rear one
 * @param centerDropMeters how much lower the middle wheels are, zero or more
 * @param motorsPerSide motors on the gearbox of each side
 * @param treadStiffnessNewtonsPerMeter force that squashes the tread of one wheel and the carpet
 *     under it, per meter
 */
public record TankDriveLayout(
    double axleSpacingMeters,
    double centerDropMeters,
    int motorsPerSide,
    double treadStiffnessNewtonsPerMeter) {

  /** Rejects values that cannot be simulated. */
  public TankDriveLayout {
    requirePositive("axleSpacingMeters", axleSpacingMeters);
    requirePositive("treadStiffnessNewtonsPerMeter", treadStiffnessNewtonsPerMeter);
    if (!Double.isFinite(centerDropMeters) || centerDropMeters < 0.0) {
      throw new IllegalArgumentException("centerDropMeters must be finite and zero or more");
    }
    if (motorsPerSide < 1) {
      throw new IllegalArgumentException("motorsPerSide must be at least 1");
    }
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
