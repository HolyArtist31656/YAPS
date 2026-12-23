// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import yaps.core.config.DrivetrainVendorProfile;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.sensors.BodyFrameImuPreset;

/** Verification tests for fluent config ergonomics, Tier 4 determinism, and Tier 5 RMSE parity. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class FluentConfigAndReplayParityTest {

  @Test
  void fluentBuilderConfiguresVendorProfilesCleanly() {
    RobotSimulationConfig phoenix =
        RobotSimulationConfig.builder()
            .withPhoenixSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 58.0, 0.62)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withDeterministicSeed(9001L)
            .build();

    assertEquals(DrivetrainVendorProfile.PHOENIX_SWERVE, phoenix.vendorProfile());
    assertEquals(250.0, phoenix.vendorProfile().defaultOdometryHz(), 1.0e-9);
    assertEquals(58.0, phoenix.chassisMassKilograms(), 1.0e-9);
  }

  @Test
  void fullMatchReplayProducesBitExactIdenticalShaDigest() {
    RobotSimulationConfig configA =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDeterministicSeed(1337L)
            .build();
    RobotSimulationConfig configB =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDeterministicSeed(1337L)
            .build();
    RobotSimulationConfig differentSeed =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDeterministicSeed(7331L)
            .build();

    MatchReplayVerifier.ReplayVerificationResult runA =
        MatchReplayVerifier.runDeterministicMatch(
            configA, MatchReplayVerifier.FULL_MATCH_DURATION_SECONDS);
    MatchReplayVerifier.ReplayVerificationResult runB =
        MatchReplayVerifier.runDeterministicMatch(
            configB, MatchReplayVerifier.FULL_MATCH_DURATION_SECONDS);
    MatchReplayVerifier.ReplayVerificationResult runDifferent =
        MatchReplayVerifier.runDeterministicMatch(
            differentSeed, MatchReplayVerifier.FULL_MATCH_DURATION_SECONDS);

    assertEquals(7500, runA.totalTicksExecuted());
    assertEquals(64, runA.stateStreamDigest().length());
    assertEquals(runA.stateStreamDigest(), runB.stateStreamDigest());
    assertNotEquals(runA.stateStreamDigest(), runDifferent.stateStreamDigest());
    assertTrue(runA.finalBatteryVoltageVolts() > 6.0 && runA.finalBatteryVoltageVolts() < 12.8);
    assertTrue(runA.finalMotorTempCelsius() > 22.0);
  }

  @Test
  void telemetryParityEvaluatorComputesRmseAndFlagsDegradedTraces() {
    double[] hardware = new double[] {12.40, 12.10, 11.80, 11.65, 11.95};
    double[] accurateSim = new double[] {12.44, 12.06, 11.83, 11.62, 11.98};
    double[] degradedSim = new double[] {12.40, 11.20, 10.90, 11.65, 11.95};

    TelemetryParityEvaluator.ParityReport passReport =
        TelemetryParityEvaluator.evaluate(accurateSim, hardware, 0.10, 0.15);
    assertTrue(passReport.withinTolerance());
    assertTrue(passReport.rmse() < 0.05);

    TelemetryParityEvaluator.ParityReport failReport =
        TelemetryParityEvaluator.evaluate(degradedSim, hardware, 0.10, 0.15);
    assertFalse(failReport.withinTolerance());
    assertTrue(failReport.maxAbsError() > 0.8);
  }
}
