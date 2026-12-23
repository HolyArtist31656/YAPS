// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import static org.wpilib.units.Units.Seconds;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HexFormat;
import java.util.Objects;
import org.wpilib.units.measure.Time;
import yaps.core.config.RobotSimConfig;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.electrical.BrushlessMotorThermalModel;
import yaps.core.electrical.LeadAcidBatteryModel;
import yaps.core.electrical.MotorElectricalState;
import yaps.core.sensors.BodyFrameImuModel;

/**
 * Checks that the battery, drive motor and IMU models give the same numbers on every run.
 *
 * <pre>{@code
 * String first = ElectricalDeterminismCheck.runDutyCycleProfile(robot, Seconds.of(150)).digest();
 * String second = ElectricalDeterminismCheck.runDutyCycleProfile(robot, Seconds.of(150)).digest();
 * assertEquals(first, second);
 * }</pre>
 *
 * <p>It runs one motor model through a fixed sine duty cycle and loads the battery model with four
 * times its current. It does not create a {@code SimWorld}, so robot motion, contacts and game
 * pieces are not checked.
 */
@SuppressWarnings("deprecation") // RobotSimulationConfig is still the engine's own format.
public final class ElectricalDeterminismCheck {

  /** Time between two steps of the profile, one robot period (50 Hz). */
  static final double STEP_SECONDS = 0.02;

  private static final double AMBIENT_TEMPERATURE_CELSIUS = 22.0;

  private ElectricalDeterminismCheck() {}

  /**
   * Values at the end of a run, and a hash of every value on the way there.
   *
   * @param stepCount number of 20 ms steps
   * @param finalBatteryVoltageVolts battery voltage after the last step
   * @param finalMotorTemperatureCelsius winding temperature of the drive motor after the last step
   * @param digest SHA-256 of the battery, motor and IMU values of all steps, in lowercase hex
   */
  public record DutyCycleProfileResult(
      int stepCount,
      double finalBatteryVoltageVolts,
      double finalMotorTemperatureCelsius,
      String digest) {}

  /**
   * Runs the duty-cycle profile with the battery, drive motor, current limits, IMU and seed of a
   * robot.
   *
   * @param config robot to check
   * @param duration length of the profile, above zero
   * @return end values and hash
   */
  public static DutyCycleProfileResult runDutyCycleProfile(
      final RobotSimConfig config, final Time duration) {
    RobotSimulationConfig robot =
        Objects.requireNonNull(config, "config must not be null").toImmutableConfig();
    return run(
        robot,
        robot.driveStatorCurrentLimitAmps(),
        robot.driveSupplyCurrentLimitAmps(),
        Objects.requireNonNull(duration, "duration must not be null").in(Seconds));
  }

  static DutyCycleProfileResult run(
      final RobotSimulationConfig config,
      final double statorCurrentLimitAmps,
      final double supplyCurrentLimitAmps,
      final double durationSeconds) {
    if (!Double.isFinite(durationSeconds) || durationSeconds <= 0.0) {
      throw new IllegalArgumentException("The duration must be finite and above 0 s");
    }
    LeadAcidBatteryModel battery =
        new LeadAcidBatteryModel(config.batteryPack(), AMBIENT_TEMPERATURE_CELSIUS);
    BrushlessMotorThermalModel motor =
        new BrushlessMotorThermalModel(
            config.driveMotorPreset(),
            statorCurrentLimitAmps,
            supplyCurrentLimitAmps,
            AMBIENT_TEMPERATURE_CELSIUS);
    MotorElectricalState motorState = new MotorElectricalState();
    BodyFrameImuModel imu = new BodyFrameImuModel(config.imuPreset(), config.deterministicSeed());

    MessageDigest digest = newSha256();
    ByteBuffer frame = ByteBuffer.allocate(Double.BYTES * 5).order(ByteOrder.LITTLE_ENDIAN);

    int steps = (int) Math.round(durationSeconds / STEP_SECONDS);
    double voltage = battery.terminalVoltageVolts();
    double temperature = AMBIENT_TEMPERATURE_CELSIUS;

    // StrictMath, because the last digit of Math.sin and Math.cos may differ between CPUs.
    for (int step = 0; step < steps; step++) {
      double t = step * STEP_SECONDS;
      double dutyCycle = 0.55 + 0.35 * StrictMath.sin(0.25 * t);
      double rotorSpeed = 280.0 * dutyCycle;
      motor.stepVoltage(dutyCycle * voltage, voltage, rotorSpeed, STEP_SECONDS, motorState);
      double totalCurrent = 4.0 * Math.abs(motorState.supplyCurrentAmps()) + 8.0;
      voltage = battery.step(totalCurrent, STEP_SECONDS);
      temperature = motorState.windingTemperatureCelsius();

      BodyFrameImuModel.ImuSample imuSample =
          imu.sample(
              1.0,
              0.0,
              0.0,
              0.0,
              1.5 * StrictMath.cos(0.3 * t),
              0.4 * StrictMath.sin(0.5 * t),
              0.0,
              0.0,
              0.0,
              0.8 * StrictMath.sin(0.2 * t),
              STEP_SECONDS,
              true);

      frame.clear();
      frame.putDouble(voltage);
      frame.putDouble(temperature);
      frame.putDouble(imuSample.accelXMpsSq());
      frame.putDouble(imuSample.accelZMpsSq());
      frame.putDouble(imuSample.gyroZRadPerSec());
      digest.update(frame.array());
    }
    return new DutyCycleProfileResult(
        steps, voltage, temperature, HexFormat.of().formatHex(digest.digest()));
  }

  private static MessageDigest newSha256() {
    try {
      return MessageDigest.getInstance("SHA-256");
    } catch (NoSuchAlgorithmException ex) {
      throw new IllegalStateException("SHA-256 MessageDigest is unavailable", ex);
    }
  }
}
