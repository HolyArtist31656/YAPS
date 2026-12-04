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
 * Tier 4 full-match deterministic replay verifier executing 150-second FRC match profiles with
 * coupled battery sag, thermal motors, and seeded IMU telemetry to produce a bit-exact SHA-256
 * digest.
 */
public final class MatchReplayVerifier {

  /** Standard FRC match duration in seconds (15 s autonomous + 135 s teleop). */
  public static final double FULL_MATCH_DURATION_SECONDS = 150.0;

  /** Standard WPILib robot loop step duration in seconds (50 Hz). */
  public static final double NOMINAL_LOOP_DT_SECONDS = 0.02;

  private static final double AMBIENT_TEMP_CELSIUS = 22.0;

  private MatchReplayVerifier() {}

  /**
   * Outcome of a deterministic full-match replay verification run.
   *
   * @param totalTicksExecuted total 50 Hz ticks simulated
   * @param finalBatteryVoltageVolts terminal battery voltage at match end
   * @param finalMotorTempCelsius drive motor winding temperature at match end
   * @param stateStreamDigest lowercase hex SHA-256 digest of the full telemetry stream
   */
  public record ReplayVerificationResult(
      int totalTicksExecuted,
      double finalBatteryVoltageVolts,
      double finalMotorTempCelsius,
      String stateStreamDigest) {}

  /**
   * Executes a deterministic full-match simulation for the given configuration and hashes every
   * tick's electro-thermal and IMU state into a canonical SHA-256 digest.
   *
   * @param config validated robot simulation configuration
   * @param durationSeconds total match duration to simulate in seconds
   * @return replay verification summary and SHA-256 digest
   */
  public static ReplayVerificationResult runDeterministicMatch(
      final RobotSimulationConfig config, final double durationSeconds) {
    Objects.requireNonNull(config, "config must not be null");
    if (!Double.isFinite(durationSeconds) || durationSeconds <= 0.0) {
      throw new IllegalArgumentException("durationSeconds must be finite and > 0");
    }

    SeasonFieldRegistry registry = SeasonFieldRegistry.discover();
    registry
        .findByIdentifier(config.seasonFieldIdentifier())
        .orElseThrow(
            () ->
                new IllegalArgumentException(
                    "Unknown season field: " + config.seasonFieldIdentifier()));

    LeadAcidBatteryModel battery =
        new LeadAcidBatteryModel(0.015, 0.008, 2.5, 0.012, 45.0, 1.0, AMBIENT_TEMP_CELSIUS);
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
