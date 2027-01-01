// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.AnisotropicFrictionCircleTireModel;
import yaps.core.drivetrain.DynamicLugreTireModel;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.drivetrain.TireContactModel;
import yaps.core.drivetrain.TireForceResult;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;
import yaps.core.sensors.BodyFrameImuModel;

/**
 * Coulomb friction bounds of the tire models and the drive, rest without drift, and bit-exact
 * repetition of stepped runs with pose resets.
 */
@SuppressWarnings("deprecation") // Uses YapsWorld, the engine behind SimWorld.
final class YapsFrictionConeAndSlipBoundsTest {

  private static final double GRAVITY = BodyFrameImuModel.STANDARD_GRAVITY_MPS2;
  private static final double PERIOD_SECONDS = 0.02;
  private static final double SUBSTEP_SECONDS = 0.001;

  private static final List<SwerveWheelPreset> WHEELS =
      List.of(
          SwerveWheelPreset.COLSON_PERFORMA_WORN,
          SwerveWheelPreset.BILLET_BLUE_NITRILE,
          SwerveWheelPreset.PRINTED_TPU_90A);

  private static final double[] LOADS_NEWTONS = {0.5, 140.0, 600.0};
  private static final double[] SLIPS_MPS = {-10.0, -1.0, -0.2, -0.001, 0.0, 0.001, 0.2, 1.0, 10.0};

  @Test
  void tireForcesStayInsideTheFrictionEllipseAndOpposeSlip() {
    final TireForceResult result = new TireForceResult();
    for (final SwerveWheelPreset wheel : WHEELS) {
      final AnisotropicFrictionCircleTireModel model =
          new AnisotropicFrictionCircleTireModel(wheel);
      for (final double load : LOADS_NEWTONS) {
        for (final double slipX : SLIPS_MPS) {
          for (final double slipY : SLIPS_MPS) {
            model.computeContactForce(load, slipX, slipY, 1.0, 5.0, SUBSTEP_SECONDS, result);
            assertInsideStaticCone(wheel, load, result);
            assertTrue(
                result.longitudinalForceNewtons() * slipX + result.lateralForceNewtons() * slipY
                    <= 0.0,
                "Kinetic friction must not add energy");
          }
        }
        for (final double demandX : new double[] {-5000.0, 0.0, 5000.0}) {
          for (final double demandY : new double[] {-5000.0, 0.0, 5000.0}) {
            model.limitToStaticGrip(load, demandX, demandY, result);
            assertInsideStaticCone(wheel, load, result);
          }
        }
      }
    }
  }

  @Test
  void slidingForceStaysInsideTheKineticEllipseAtHighSlip() {
    final TireForceResult result = new TireForceResult();
    final double load = 140.0;
    for (final SwerveWheelPreset wheel : WHEELS) {
      final AnisotropicFrictionCircleTireModel model =
          new AnisotropicFrictionCircleTireModel(wheel);
      model.computeContactForce(load, -8.0, 6.0, 1.0, 0.0, SUBSTEP_SECONDS, result);
      final double norm =
          Math.hypot(
              result.longitudinalForceNewtons() / (wheel.kineticFrictionLongitudinal() * load),
              result.lateralForceNewtons() / (wheel.kineticFrictionLateral() * load));
      assertTrue(norm <= 1.0 + 1e-12, wheel.name() + " norm " + norm);
      assertTrue(result.isSlipping());
    }
  }

  @Test
  void bristleForcesStayInsideTheStaticEllipseThroughSlipReversals() {
    final TireForceResult result = new TireForceResult();
    for (final SwerveWheelPreset wheel : WHEELS) {
      final DynamicLugreTireModel model = new DynamicLugreTireModel(wheel);
      for (final double load : LOADS_NEWTONS) {
        for (int step = 0; step < 2_000; step++) {
          final double slipX = SLIPS_MPS[(step / 50) % SLIPS_MPS.length];
          final double slipY = SLIPS_MPS[(step / 70) % SLIPS_MPS.length];
          model.computeContactForce(load, slipX, slipY, 1.0, 5.0, SUBSTEP_SECONDS, result);
          assertInsideStaticCone(wheel, load, result);
        }
      }
    }
  }

  @Test
  void tireModelsProduceNoForceAtRest() {
    final SwerveWheelPreset wheel = SwerveWheelPreset.BILLET_BLUE_NITRILE;
    final List<TireContactModel> models =
        List.of(new AnisotropicFrictionCircleTireModel(wheel), new DynamicLugreTireModel(wheel));
    final TireForceResult result = new TireForceResult();
    for (final TireContactModel model : models) {
      for (int step = 0; step < 5_000; step++) {
        model.computeContactForce(140.0, 0.0, 0.0, 0.0, 0.0, SUBSTEP_SECONDS, result);
        assertTrue(result.longitudinalForceNewtons() == 0.0);
        assertTrue(result.lateralForceNewtons() == 0.0);
        assertTrue(result.scrubTorqueNm() == 0.0);
      }
    }
  }

  @Test
  void bristleStateResetReplaysTheSameBits() {
    final DynamicLugreTireModel model =
        new DynamicLugreTireModel(SwerveWheelPreset.BILLET_BLUE_NITRILE);
    final long[] first = bristleTrace(model);
    for (int repeat = 0; repeat < 3; repeat++) {
      model.resetState();
      assertArrayEquals(first, bristleTrace(model));
    }
  }

  @Test
  void chassisAccelerationNeverExceedsTireGrip() {
    // Low grip, so that the tires and not the motors set the limit.
    final SwerveWheelPreset wheel = SwerveWheelPreset.COLSON_PERFORMA_WORN;
    final double limit = wheel.staticFrictionLongitudinal() * GRAVITY;
    final double[][] targets = {{10.0, 0.0}, {-10.0, 0.0}, {0.0, 10.0}, {7.0, -7.0}, {0.0, 0.0}};
    try (YapsWorld world = YapsWorld.createHeadless(config(wheel))) {
      TelemetryPose previous = world.robotPoseBlueOrigin(0);
      double previousDx = 0.0;
      double previousDy = 0.0;
      double peak = 0.0;
      for (final double[] target : targets) {
        world.setHolonomicDriveTarget(target[0], target[1], 0.0);
        for (int period = 0; period < 40; period++) {
          world.advanceRobotPeriod();
          final TelemetryPose pose = world.robotPoseBlueOrigin(0);
          final double dx = pose.xMeters() - previous.xMeters();
          final double dy = pose.yMeters() - previous.yMeters();
          final double acceleration =
              Math.hypot(dx - previousDx, dy - previousDy) / (PERIOD_SECONDS * PERIOD_SECONDS);
          assertTrue(acceleration <= limit + 1e-6, "acceleration " + acceleration);
          peak = Math.max(peak, acceleration);
          previous = pose;
          previousDx = dx;
          previousDy = dy;
        }
      }
      assertTrue(peak > 0.5 * limit, "The run must load the tires, peak was " + peak);
    }
  }

  @Test
  void zeroVoltageAndZeroVelocityTargetDoNotMoveARestingRobot() {
    for (final boolean velocityControl : new boolean[] {false, true}) {
      try (YapsWorld world =
          YapsWorld.createHeadless(config(SwerveWheelPreset.BILLET_BLUE_NITRILE))) {
        if (velocityControl) {
          world.setHolonomicDriveTarget(0.0, 0.0, 0.0);
        } else {
          world.setDriveModuleVoltages(0.0, 0.0, 0.0, 0.0);
        }
        final TelemetryPose start = world.robotPoseBlueOrigin(0);
        for (int period = 0; period < 500; period++) {
          world.advanceRobotPeriod();
        }
        assertEquals(start, world.robotPoseBlueOrigin(0));
        for (int module = 0; module < 4; module++) {
          assertTrue(world.driveModuleRotorPositionRadians(module) == 0.0);
          assertTrue(world.driveModuleRotorVelocityRadPerSec(module) == 0.0);
        }
      }
    }
  }

  @Test
  void robotPutDownAtRestAfterDrivingDoesNotDrift() {
    try (YapsWorld world =
        YapsWorld.createHeadless(config(SwerveWheelPreset.BILLET_BLUE_NITRILE))) {
      world.setHolonomicDriveTarget(2.0, 1.0, 3.0);
      for (int period = 0; period < 50; period++) {
        world.advanceRobotPeriod();
      }
      world.setHolonomicDriveTarget(0.0, 0.0, 0.0);
      world.setRobotPose(4.0, 3.0, world.robotOriginHeightMeters(), 0.7, true);
      final TelemetryPose start = world.robotPoseBlueOrigin(0);
      for (int period = 0; period < 500; period++) {
        world.advanceRobotPeriod();
      }
      final TelemetryPose end = world.robotPoseBlueOrigin(0);
      assertEquals(start.xMeters(), end.xMeters());
      assertEquals(start.yMeters(), end.yMeters());
      // The yaw goes through atan2, cos and sin in every substep, which may round the last bit.
      assertEquals(start.qw(), end.qw(), 1e-12);
      assertEquals(start.qz(), end.qz(), 1e-12);
    }
  }

  @Test
  void freshWorldsReplaySteppedRunsWithPoseResetsBitForBit() {
    final long[] first = steppedRun(null);
    for (int repeat = 0; repeat < 3; repeat++) {
      assertArrayEquals(first, steppedRun(null));
    }
  }

  @Test
  void liveMujocoRestingRobotDoesNotDrift() {
    final Path library = NativeLibraryTestSupport.requireMujoco();
    try (YapsWorld world =
        YapsWorld.create(config(SwerveWheelPreset.BILLET_BLUE_NITRILE), library)) {
      // Let the chassis settle onto the carpet first.
      for (int period = 0; period < 50; period++) {
        world.advanceRobotPeriod();
      }
      final TelemetryPose start = world.robotPoseBlueOrigin(0);
      for (int period = 0; period < 250; period++) {
        world.advanceRobotPeriod();
      }
      final TelemetryPose end = world.robotPoseBlueOrigin(0);
      assertEquals(start.xMeters(), end.xMeters(), 1e-3);
      assertEquals(start.yMeters(), end.yMeters(), 1e-3);
      assertEquals(start.qz(), end.qz(), 1e-3);
    }
  }

  @Test
  void liveMujocoFreshWorldsReplaySteppedRunsWithPoseResetsBitForBit() {
    final Path library = NativeLibraryTestSupport.requireMujoco();
    assertArrayEquals(steppedRun(library), steppedRun(library));
  }

  private static RobotSimulationConfig config(final SwerveWheelPreset wheel) {
    return RobotSimulationConfig.builder()
        .withYassSwerve(wheel, 55.0, 0.58)
        .withDeterministicSeed(2027L)
        .build();
  }

  /**
   * Drives, puts the robot back at rest and drives again, three times in one new world. Returns the
   * raw bits of the state after every period. A pose reset does not reset the battery or the motor
   * temperatures, so the rounds are not compared with each other, only whole runs.
   */
  private static long[] steppedRun(final @Nullable Path library) {
    final RobotSimulationConfig config = config(SwerveWheelPreset.BILLET_BLUE_NITRILE);
    final List<Long> trace = new ArrayList<>();
    try (YapsWorld world =
        library == null
            ? YapsWorld.createHeadless(config)
            : YapsWorld.create(config, library)) {
      for (int round = 0; round < 3; round++) {
        world.setRobotPose(4.0, 3.0, world.robotOriginHeightMeters(), 0.4, true);
        world.setDriveModuleInputs(8.0, 7.0, 8.0, 7.0, 0.3, 0.3, -0.2, -0.2);
        for (int period = 0; period < 25; period++) {
          appendState(trace, world, world.stepRobotPeriod());
        }
        world.setHolonomicDriveTarget(-2.0, 1.5, 2.0);
        for (int period = 0; period < 25; period++) {
          appendState(trace, world, world.stepRobotPeriod());
        }
      }
    }
    return trace.stream().mapToLong(Long::longValue).toArray();
  }

  private static void appendState(
      final List<Long> trace, final YapsWorld world, final YapsWorldSnapshot snapshot) {
    final TelemetryPose pose = snapshot.robotPoseBlueOrigin();
    final BodyFrameImuModel.ImuSample imu = snapshot.imuSample();
    addBits(trace, pose.xMeters(), pose.yMeters(), pose.zMeters());
    addBits(trace, pose.qw(), pose.qx(), pose.qy(), pose.qz());
    addBits(trace, snapshot.batteryVoltageVolts(), snapshot.peakMotorWindingTempCelsius());
    addBits(trace, imu.accelXMpsSq(), imu.accelYMpsSq(), imu.accelZMpsSq());
    addBits(trace, imu.gyroXRadPerSec(), imu.gyroYRadPerSec(), imu.gyroZRadPerSec());
    for (int module = 0; module < 4; module++) {
      addBits(
          trace,
          world.driveModuleRotorPositionRadians(module),
          world.driveModuleRotorVelocityRadPerSec(module),
          world.driveModuleStatorCurrentAmps(module));
    }
  }

  private static void addBits(final List<Long> trace, final double... values) {
    for (final double value : values) {
      trace.add(Double.doubleToRawLongBits(value));
    }
  }

  private static long[] bristleTrace(final DynamicLugreTireModel model) {
    final TireForceResult result = new TireForceResult();
    final List<Long> trace = new ArrayList<>();
    for (int step = 0; step < 500; step++) {
      final double slip = SLIPS_MPS[(step / 20) % SLIPS_MPS.length];
      model.computeContactForce(140.0, slip, -0.5 * slip, 1.0, 2.0, SUBSTEP_SECONDS, result);
      addBits(
          trace,
          result.longitudinalForceNewtons(),
          result.lateralForceNewtons(),
          result.scrubTorqueNm());
    }
    return trace.stream().mapToLong(Long::longValue).toArray();
  }

  private static void assertInsideStaticCone(
      final SwerveWheelPreset wheel, final double load, final TireForceResult result) {
    final double norm =
        Math.hypot(
            result.longitudinalForceNewtons() / (wheel.staticFrictionLongitudinal() * load),
            result.lateralForceNewtons() / (wheel.staticFrictionLateral() * load));
    assertTrue(norm <= 1.0 + 1e-12, wheel.name() + " at " + load + " N: norm " + norm);
  }
}
