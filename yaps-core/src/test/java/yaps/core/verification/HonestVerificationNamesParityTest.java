// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Seconds;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import yaps.core.bus.CanBusProfile;
import yaps.core.bus.DeterministicCanBus;
import yaps.core.config.RobotSimConfig;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.verification.ElectricalDeterminismCheck.DutyCycleProfileResult;

/** Compares each renamed type with the deprecated one that forwards to it. */
@SuppressWarnings("deprecation") // Compares with the older names.
final class HonestVerificationNamesParityTest {

  /** Hash of 30 s with the default robot, 80 A stator limit and 60 A supply limit. */
  private static final String HASH_ON_EVERY_CPU =
      "7a1c79b6437b87550e8f8079e670241dd73084df097a7cd2f14f813ec33e3e65";

  private static RobotSimConfig robot(final double statorAmps, final double supplyAmps) {
    return new RobotSimConfig()
        .withStatorCurrentLimit(Amps.of(statorAmps))
        .withSupplyCurrentLimit(Amps.of(supplyAmps));
  }

  // ElectricalDeterminismCheck

  @Test
  void determinismCheckMatchesTheOlderVerifierAtItsFixedCurrentLimits() {
    RobotSimConfig robot = robot(80.0, 60.0);
    DutyCycleProfileResult result =
        ElectricalDeterminismCheck.runDutyCycleProfile(robot, Seconds.of(30.0));
    MatchReplayVerifier.ReplayVerificationResult older =
        MatchReplayVerifier.runDeterministicMatch(robot.toImmutableConfig(), 30.0);
    assertEquals(1500, result.stepCount());
    assertEquals(older.totalTicksExecuted(), result.stepCount());
    assertEquals(older.finalBatteryVoltageVolts(), result.finalBatteryVoltageVolts());
    assertEquals(older.finalMotorTempCelsius(), result.finalMotorTemperatureCelsius());
    assertEquals(older.stateStreamDigest(), result.digest());
  }

  /** Fails on some CPUs if a model behind the hash uses Math.sin, cos, exp or log again. */
  @Test
  void bothChecksGiveTheSameHashOnEveryCpu() {
    RobotSimulationConfig robot = RobotSimulationConfig.builder().build();
    assertEquals(
        HASH_ON_EVERY_CPU,
        MatchReplayVerifier.runDeterministicMatch(robot, 30.0).stateStreamDigest());
    assertEquals(
        HASH_ON_EVERY_CPU, ElectricalDeterminismCheck.run(robot, 80.0, 60.0, 30.0).digest());
  }

  @Test
  void determinismCheckUsesTheCurrentLimitsOfTheRobot() {
    DutyCycleProfileResult strong =
        ElectricalDeterminismCheck.runDutyCycleProfile(robot(80.0, 60.0), Seconds.of(30.0));
    DutyCycleProfileResult weak =
        ElectricalDeterminismCheck.runDutyCycleProfile(robot(20.0, 15.0), Seconds.of(30.0));
    assertNotEquals(strong.digest(), weak.digest());
    assertTrue(weak.finalMotorTemperatureCelsius() < strong.finalMotorTemperatureCelsius());
    assertEquals(
        weak, ElectricalDeterminismCheck.runDutyCycleProfile(robot(20.0, 15.0), Seconds.of(30.0)));
  }

  @Test
  void determinismCheckRejectsAnEmptyProfile() {
    for (double seconds : new double[] {0.0, -1.0, Double.NaN}) {
      assertThrows(
          IllegalArgumentException.class,
          () ->
              ElectricalDeterminismCheck.runDutyCycleProfile(
                  new RobotSimConfig(), Seconds.of(seconds)));
    }
  }

  // SysIdFeedforwardFitter

  @Test
  void feedforwardFitterFindsTheGainsAndMatchesTheOlderCalibrator() {
    List<SysIdFeedforwardFitter.Sample> samples = new ArrayList<>();
    List<WpilogSysIdCalibrator.SysIdSample> olderSamples = new ArrayList<>();
    for (int i = 0; i < 200; i++) {
      double time = 0.02 * i;
      double velocity = 5.0 * Math.sin(1.7 * time) + 0.3 * time;
      double acceleration = 8.5 * Math.cos(1.7 * time) + 0.3;
      double voltage = 0.2 * Math.signum(velocity) + 0.12 * velocity + 0.02 * acceleration;
      samples.add(new SysIdFeedforwardFitter.Sample(time, voltage, velocity));
      olderSamples.add(new WpilogSysIdCalibrator.SysIdSample(time, voltage, velocity));
    }
    SysIdFeedforwardFitter.FeedforwardFit fit = SysIdFeedforwardFitter.fitFeedforward(samples);
    assertEquals(0.2, fit.kSVolts(), 1.0e-3);
    assertEquals(0.12, fit.kVVoltsPerUnitVelocity(), 1.0e-3);
    assertEquals(0.02, fit.kAVoltsPerUnitAcceleration(), 1.0e-3);

    WpilogSysIdCalibrator.SysIdCalibrationResult older =
        WpilogSysIdCalibrator.fitFeedforward(olderSamples);
    assertEquals(older.kSVolts(), fit.kSVolts());
    assertEquals(older.kVVoltsPerUnitVel(), fit.kVVoltsPerUnitVelocity());
    assertEquals(older.kAVoltsPerUnitAccel(), fit.kAVoltsPerUnitAcceleration());
    assertEquals(older.rmseVolts(), fit.rmseVolts());
    assertEquals(older.rSquared(), fit.rSquared());
    assertEquals(older.sampleCount(), fit.sampleCount());
  }

  // PhysicsKernelConfig

  @Test
  void kernelConfigHasTheDefaultsAndLimitsOfTheOlderOne() {
    assertEquals(
        new PhysicsKernelConfig(), SimulationWorldConfig.builder().build().toPhysicsKernelConfig());
    PhysicsKernelConfig changed =
        new PhysicsKernelConfig()
            .withGravityMetersPerSecondSquared(-1.6)
            .withSubstepSeconds(0.002)
            .withDeterministicSeed(7L)
            .withMaxBodies(9)
            .withMaxActuators(3)
            .withWorkerThreads(2);
    assertEquals(new PhysicsKernelConfig(-1.6, 0.002, 7L, 9, 3, 2), changed);
    assertEquals(
        changed, new SimulationWorldConfig(-1.6, 0.002, 7L, 9, 3, 2).toPhysicsKernelConfig());

    PhysicsKernelConfig defaults = new PhysicsKernelConfig();
    assertThrows(IllegalArgumentException.class, () -> defaults.withSubstepSeconds(0.021));
    assertThrows(IllegalArgumentException.class, () -> defaults.withMaxBodies(0));
    assertThrows(IllegalArgumentException.class, () -> defaults.withWorkerThreads(65));
    assertThrows(
        IllegalArgumentException.class, () -> new SimulationWorldConfig(-9.8, 0.021, 1L, 9, 3, 0));
  }

  @Test
  void bothKernelConfigsOpenTheSameWorld() {
    Path library = NativeLibraryTestSupport.requireMujoco();
    try (NativePhysicsBridge bridge =
            NativePhysicsBridge.open(library, new PhysicsKernelConfig().withSubstepSeconds(0.002));
        NativePhysicsBridge older =
            NativePhysicsBridge.open(
                library, SimulationWorldConfig.builder().withSubstepSeconds(0.002).build())) {
      double[] state = new double[NativePhysicsBridge.BODY_STATE_VALUES];
      double[] olderState = new double[NativePhysicsBridge.BODY_STATE_VALUES];
      String falling =
          "<mujoco><worldbody><body name=\"ball\" pos=\"0 0 5\"><freejoint/>"
              + "<geom size=\"0.1\" mass=\"1\"/></body></worldbody></mujoco>";
      bridge.loadMjcf(falling);
      older.loadMjcf(falling);
      for (int i = 0; i < 100; i++) {
        bridge.step(0.002);
        older.step(0.002);
      }
      bridge.copyBodyState(0, state);
      older.copyBodyState(0, olderState);
      assertEquals(5.0 - 0.5 * 9.80665 * 0.2 * 0.2, state[2], 0.005);
      assertArrayEquals(olderState, state);
    }
  }

  // Presets

  @Test
  void pullTestedWheelIsTheSameObjectAsTheOlderPreset() {
    SwerveWheelPreset wheel = SwerveWheelPreset.BILLET_BLUE_NITRILE_PULL_TESTED;
    assertSame(wheel, SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM);
    assertEquals(1.542, wheel.staticFrictionLongitudinal());
    assertEquals("billet_blue_nitrile_pull_tested", wheel.name());
  }

  @Test
  void neutralVariationEqualsTheOlderOne() {
    assertEquals(
        GamePieceVariationSpec.rebuiltProductionAndAging(),
        GamePieceVariationSpec.foamBallProductionAndAging());
  }

  // CAN bus

  @Test
  void canBusProfileReachesTheWorld() {
    RobotSimConfig robot = new RobotSimConfig();
    assertEquals(CanBusProfile.CAN_CLASSIC, robot.getCanBus());
    robot.withCanBus(CanBusProfile.CAN_FD_SYSTEMCORE);
    assertEquals(CanBusProfile.CAN_FD_SYSTEMCORE, robot.getCanBus());
    try (SimWorld world = new SimWorld(new SimWorldConfig(robot).withHeadless(true))) {
      // One frame fills the wider bus less than it would fill a classic one.
      assertTrue(world.getCanBus().transmit(1, 1, 0.5, 0.0));
      DeterministicCanBus expected = new DeterministicCanBus(CanBusProfile.CAN_FD_SYSTEMCORE, 1L);
      DeterministicCanBus classic = new DeterministicCanBus(CanBusProfile.CAN_CLASSIC, 1L);
      expected.transmit(1, 1, 0.5, 0.0);
      classic.transmit(1, 1, 0.5, 0.0);
      assertEquals(expected.busUtilizationFraction(), world.getCanBus().busUtilizationFraction());
      assertTrue(expected.busUtilizationFraction() < classic.busUtilizationFraction());
    }
  }
}
