// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import yaps.wpilib.MotorSimAdapter;

/**
 * One swerve module with a velocity controller that runs in robot code.
 *
 * <p>The three fields below stand in for a motor controller. In your robot, a {@code TalonFX} or
 * {@code SparkFlex} and its simulation object do this job.
 */
final class DriveModule {

  /** Volts that hold one radian per second, without load. */
  private static final double VOLTS_PER_ROTOR_SPEED = 1.0 / DCMotor.getKrakenX60Foc(1).Kv;

  /** Extra volts for every radian per second that the rotor is too slow. */
  private static final double VOLTS_PER_SPEED_ERROR = 0.05;

  private final MotorSimAdapter motor;
  private final double rotorRadiansPerMeter;

  private double commandedVolts;
  private double rotorRadiansPerSecond;
  private double batteryVolts = 12.0;

  private Rotation2d angle = Rotation2d.ZERO;

  /**
   * Creates a module that stands still.
   *
   * @param name name of the drive motor
   * @param rotorRadiansPerMeter how far the rotor turns while the robot drives one meter
   */
  DriveModule(final String name, final double rotorRadiansPerMeter) {
    this.rotorRadiansPerMeter = rotorRadiansPerMeter;
    this.motor =
        new MotorSimAdapter(
            name,
            () -> commandedVolts,
            (positionRadians, radiansPerSecond, busVolts, statorAmps, timeSeconds) -> {
              rotorRadiansPerSecond = radiansPerSecond;
              batteryVolts = busVolts;
            });
  }

  /** Points the wheel and sets the motor voltage. Call this every 20 ms. */
  void setTarget(final SwerveModuleVelocity target) {
    SwerveModuleVelocity shortest = target.optimize(angle);
    angle = shortest.angle;
    double targetSpeed = shortest.velocity * rotorRadiansPerMeter;
    double volts =
        VOLTS_PER_ROTOR_SPEED * targetSpeed
            + VOLTS_PER_SPEED_ERROR * (targetSpeed - rotorRadiansPerSecond);
    commandedVolts = Math.clamp(volts, -batteryVolts, batteryVolts);
  }

  /** Returns the connection between this motor and YAPS. */
  MotorSimAdapter motor() {
    return motor;
  }

  /** Returns the wheel angle, zero forward and counter-clockwise positive. */
  Rotation2d angle() {
    return angle;
  }
}
