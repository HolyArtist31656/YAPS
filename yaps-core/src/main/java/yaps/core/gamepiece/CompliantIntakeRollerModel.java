// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

/**
 * Compliant intake roller traction model coupling gap interference, surface slip, and reaction
 * shaft torque.
 */
public final class CompliantIntakeRollerModel {

  private final double rollerRadiusMeters;
  private final double gapClearanceMeters;
  private final double radialComplianceNewtonsPerMeter;
  private final double rollerFrictionCoefficient;
  private final double viscousTractionNewtonsPerMeterPerSecond;

  /**
   * Instantaneous force and torque state of an intake roller interacting with a game piece.
   *
   * @param normalCompressionForceNewtons radial normal force compressing the game piece
   * @param tangentialDriveForceNewtons tangential force applied to the game piece along intake axis
   * @param rollerSurfaceSpeedMetersPerSecond tangential speed of the roller outer surface
   * @param slipSpeedMetersPerSecond difference between roller surface speed and piece speed
   * @param rollerReactionTorqueNewtonMeters opposing reaction torque applied to the roller shaft
   * @param engaged whether the game piece interferes with the roller gap
   */
  public record RollerContactResult(
      double normalCompressionForceNewtons,
      double tangentialDriveForceNewtons,
      double rollerSurfaceSpeedMetersPerSecond,
      double slipSpeedMetersPerSecond,
      double rollerReactionTorqueNewtonMeters,
      boolean engaged) {}

  /**
   * Creates a compliant intake roller model.
   *
   * @param rollerRadiusMeters outer radius of the intake roller in meters
   * @param gapClearanceMeters nominal gap width between roller surface and backing plate in meters
   * @param radialComplianceNewtonsPerMeter radial compression stiffness in newtons per meter
   * @param rollerFrictionCoefficient Coulomb traction coefficient between roller and game piece
   * @param viscousTractionNewtonsPerMeterPerSecond linear slip traction slope before saturation
   */
  public CompliantIntakeRollerModel(
      final double rollerRadiusMeters,
      final double gapClearanceMeters,
      final double radialComplianceNewtonsPerMeter,
      final double rollerFrictionCoefficient,
      final double viscousTractionNewtonsPerMeterPerSecond) {
    requirePositiveFinite(rollerRadiusMeters, "rollerRadiusMeters");
    requireNonNegativeFinite(gapClearanceMeters, "gapClearanceMeters");
    requirePositiveFinite(radialComplianceNewtonsPerMeter, "radialComplianceNewtonsPerMeter");
    requireNonNegativeFinite(rollerFrictionCoefficient, "rollerFrictionCoefficient");
    requirePositiveFinite(
        viscousTractionNewtonsPerMeterPerSecond, "viscousTractionNewtonsPerMeterPerSecond");
    this.rollerRadiusMeters = rollerRadiusMeters;
    this.gapClearanceMeters = gapClearanceMeters;
    this.radialComplianceNewtonsPerMeter = radialComplianceNewtonsPerMeter;
    this.rollerFrictionCoefficient = rollerFrictionCoefficient;
    this.viscousTractionNewtonsPerMeterPerSecond = viscousTractionNewtonsPerMeterPerSecond;
  }

  /**
   * Evaluates roller traction forces and shaft reaction torque for a game piece in the intake path.
   *
   * @param pieceDiameterMeters uncompressed game-piece diameter or thickness in meters
   * @param rollerAngularVelocityRadPerSec roller angular speed in radians per second
   * @param pieceParallelVelocityMetersPerSecond game-piece velocity parallel to roller tangent
   * @return roller contact force, slip, and reaction torque result
   */
  public RollerContactResult evaluate(
      final double pieceDiameterMeters,
      final double rollerAngularVelocityRadPerSec,
      final double pieceParallelVelocityMetersPerSecond) {
    requireNonNegativeFinite(pieceDiameterMeters, "pieceDiameterMeters");
    requireFinite(rollerAngularVelocityRadPerSec, "rollerAngularVelocityRadPerSec");
    requireFinite(pieceParallelVelocityMetersPerSecond, "pieceParallelVelocityMetersPerSecond");

    double surfaceSpeed = rollerAngularVelocityRadPerSec * rollerRadiusMeters;
    double slipSpeed = surfaceSpeed - pieceParallelVelocityMetersPerSecond;
    double compression = pieceDiameterMeters - gapClearanceMeters;

    if (compression <= 0.0) {
      return new RollerContactResult(0.0, 0.0, surfaceSpeed, slipSpeed, 0.0, false);
    }

    double normalForce = radialComplianceNewtonsPerMeter * compression;
    double maxTraction = rollerFrictionCoefficient * normalForce;
    double unclampedDrive = viscousTractionNewtonsPerMeterPerSecond * slipSpeed;
    double driveForce = Math.max(-maxTraction, Math.min(maxTraction, unclampedDrive));
    double reactionTorque = -driveForce * rollerRadiusMeters;

    return new RollerContactResult(
        normalForce, driveForce, surfaceSpeed, slipSpeed, reactionTorque, true);
  }

  private static void requireFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(fieldName + " must be finite");
    }
  }

  private static void requirePositiveFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(fieldName + " must be finite and > 0");
    }
  }

  private static void requireNonNegativeFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(fieldName + " must be finite and >= 0");
    }
  }
}
