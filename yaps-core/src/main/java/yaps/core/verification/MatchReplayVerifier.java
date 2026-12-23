// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import java.util.Objects;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.field.SeasonFieldRegistry;

/**
 * Tier 4 determinism check for the battery, drive motor and IMU models.
 *
 * <p>It drives one motor model with a fixed sine duty-cycle profile, loads the battery model with
 * four times that current, samples the seeded IMU model, and hashes the outputs with SHA-256. It
 * does not step a {@code YapsWorld}, so chassis motion, contacts and game pieces are not covered.
 *
 * @deprecated Use {@link ElectricalDeterminismCheck}. The new name says what is checked, and it
 *     uses the current limits of your robot.
 */
@Deprecated
public final class MatchReplayVerifier {

  /** Standard FRC match duration in seconds (15 s autonomous + 135 s teleop). */
  public static final double FULL_MATCH_DURATION_SECONDS = 150.0;

  /** Standard WPILib robot loop step duration in seconds (50 Hz). */
  public static final double NOMINAL_LOOP_DT_SECONDS = ElectricalDeterminismCheck.STEP_SECONDS;

  private static final double STATOR_CURRENT_LIMIT_AMPS = 80.0;
  private static final double SUPPLY_CURRENT_LIMIT_AMPS = 60.0;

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

    ElectricalDeterminismCheck.DutyCycleProfileResult result =
        ElectricalDeterminismCheck.run(
            config, STATOR_CURRENT_LIMIT_AMPS, SUPPLY_CURRENT_LIMIT_AMPS, durationSeconds);
    return new ReplayVerificationResult(
        result.stepCount(),
        result.finalBatteryVoltageVolts(),
        result.finalMotorTemperatureCelsius(),
        result.digest());
  }
}
