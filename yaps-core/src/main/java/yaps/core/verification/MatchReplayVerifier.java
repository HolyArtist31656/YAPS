// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HexFormat;
import java.util.Objects;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.electrical.BrushlessMotorThermalModel;
import yaps.core.electrical.LeadAcidBatteryModel;
import yaps.core.electrical.MotorElectricalState;
import yaps.core.field.SeasonFieldRegistry;
import yaps.core.sensors.BodyFrameImuModel;

/**
 * Tier 4 determinism check for the battery, drive motor and IMU models.
 *
 * <p>It drives one motor model with a fixed sine duty-cycle profile, loads the battery model with
 * four times that current, samples the seeded IMU model, and hashes the outputs with SHA-256. It
 * does not step a {@code YapsWorld}, so chassis motion, contacts and game pieces are not covered.
 */
@SuppressWarnings("deprecation") // The engine still uses RobotSimulationConfig.
public final class MatchReplayVerifier {

  /** Standard FRC match duration in seconds (15 s autonomous + 135 s teleop). */
  public static final double FULL_MATCH_DURATION_SECONDS = 150.0;

  /** Standard WPILib robot loop step duration in seconds (50 Hz). */
  public static final double NOMINAL_LOOP_DT_SECONDS = 0.02;

  private static final double AMBIENT_TEMP_CELSIUS = 22.0;

  private MatchReplayVerifier() {}

  /**
   * Outcome of one run of the duty-cycle profile.
   *
   * @param totalTicksExecuted total 50 Hz ticks simulated
   * @param finalBatteryVoltageVolts terminal battery voltage at the end of the run
   * @param finalMotorTempCelsius drive motor winding temperature at the end of the run
   * @param stateStreamDigest lowercase hex SHA-256 digest of the battery, motor and IMU outputs
   */
  public record ReplayVerificationResult(
      int totalTicksExecuted,
      double finalBatteryVoltageVolts,
      double finalMotorTempCelsius,
      String stateStreamDigest) {}

  /**
   * Runs the sine duty-cycle profile at 50 Hz and hashes the battery voltage, winding temperature
   * and IMU outputs of every tick.
   *
   * <p>The battery pack, drive motor, IMU preset and seed come from {@code config}. The current
   * limits are fixed at 80 A stator and 60 A supply.
   *
   * @param config validated robot simulation configuration
   * @param durationSeconds profile duration in seconds
   * @return end-of-run values and SHA-256 digest
   */
  public static ReplayVerificationResult runDeterministicMatch(
      final RobotSimulationConfig config, final double durationSeconds) {
    Objects.requireNonNull(config, "config must not be null");
    if (!Double.isFinite(durationSeconds) || durationSeconds <= 0.0) {
      throw new IllegalArgumentException("durationSeconds must be finite and > 0");
    }

    SeasonFieldRegistry registry = SeasonFieldRegistry.discover();
    if (registry.findByIdentifier(config.seasonFieldIdentifier()).isEmpty()) {
      throw new IllegalArgumentException("Unknown season field: " + config.seasonFieldIdentifier());
    }

    LeadAcidBatteryModel battery =
        new LeadAcidBatteryModel(config.batteryPack(), AMBIENT_TEMP_CELSIUS);
    BrushlessMotorThermalModel motor =
        new BrushlessMotorThermalModel(config.driveMotorPreset(), 80.0, 60.0, AMBIENT_TEMP_CELSIUS);
    MotorElectricalState motorState = new MotorElectricalState();
    BodyFrameImuModel imu = new BodyFrameImuModel(config.imuPreset(), config.deterministicSeed());

    MessageDigest digest = newSha256();
    ByteBuffer frame = ByteBuffer.allocate(Double.BYTES * 5).order(ByteOrder.LITTLE_ENDIAN);

    int totalTicks = (int) Math.round(durationSeconds / NOMINAL_LOOP_DT_SECONDS);
    double lastVoltage = battery.terminalVoltageVolts();
    double lastTemp = AMBIENT_TEMP_CELSIUS;

    for (int tick = 0; tick < totalTicks; tick++) {
      double t = tick * NOMINAL_LOOP_DT_SECONDS;
      double dutyCycle = 0.55 + 0.35 * Math.sin(0.25 * t);
      double rotorSpeed = 280.0 * dutyCycle;
      motor.stepVoltage(
          dutyCycle * lastVoltage, lastVoltage, rotorSpeed, NOMINAL_LOOP_DT_SECONDS, motorState);
      double totalCurrent = 4.0 * Math.abs(motorState.supplyCurrentAmps()) + 8.0;
      lastVoltage = battery.step(totalCurrent, NOMINAL_LOOP_DT_SECONDS);
      lastTemp = motorState.windingTemperatureCelsius();

      BodyFrameImuModel.ImuSample imuSample =
          imu.sample(
              1.0,
              0.0,
              0.0,
              0.0,
              1.5 * Math.cos(0.3 * t),
              0.4 * Math.sin(0.5 * t),
              0.0,
              0.0,
              0.0,
              0.8 * Math.sin(0.2 * t),
              NOMINAL_LOOP_DT_SECONDS,
              true);

      frame.clear();
      frame.putDouble(lastVoltage);
      frame.putDouble(lastTemp);
      frame.putDouble(imuSample.accelXMpsSq());
      frame.putDouble(imuSample.accelZMpsSq());
      frame.putDouble(imuSample.gyroZRadPerSec());
      digest.update(frame.array());
    }

    String hex = HexFormat.of().formatHex(digest.digest());
    return new ReplayVerificationResult(totalTicks, lastVoltage, lastTemp, hex);
  }

  private static MessageDigest newSha256() {
    try {
      return MessageDigest.getInstance("SHA-256");
    } catch (NoSuchAlgorithmException ex) {
      throw new IllegalStateException("SHA-256 MessageDigest is unavailable", ex);
    }
  }
}
