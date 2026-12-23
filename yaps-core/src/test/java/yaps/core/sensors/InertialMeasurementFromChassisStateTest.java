// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.spi.HardwareSimulationAdapter;

/** Verifies that the simulated IMU follows the MuJoCo chassis state in the body frame. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class InertialMeasurementFromChassisStateTest {

  private static final double GRAVITY = BodyFrameImuModel.STANDARD_GRAVITY_MPS2;
  private static final double SUBSTEP_SECONDS = 0.001;
  private static final double TICK_SECONDS = 0.02;
  // Pigeon 2 white noise at 1 kHz is 0.0055 rad/s and 0.047 m/s^2 (one sigma).
  private static final double GYRO_TOLERANCE = 0.03;

  /** Records the IMU at every 1 kHz substep, because the 50 Hz snapshot would miss spikes. */
  private static final class SubstepRecorder implements HardwareSimulationAdapter {
    private final List<BodyFrameImuModel.ImuSample> samples = new ArrayList<>();
    private @Nullable YapsWorld world;

    @Override
    public String adapterName() {
      return "imu-substep-recorder";
    }

    @Override
    public double readCommandedOutput(final double simulatedTimeSeconds) {
      samples.add(Objects.requireNonNull(world).latestImuSample());
      return 0.0;
    }

    @Override
    public void publishPhysicsState(
        final double rotorPositionRadians,
        final double rotorVelocityRadPerSec,
        final double busVoltageVolts,
        final double simulatedTimeSeconds) {}
  }

  private static RobotSimulationConfig config(final SubstepRecorder recorder) {
    return RobotSimulationConfig.builder()
        .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
        .withDeterministicSeed(99L)
        .withHardwareAdapter(recorder)
        .build();
  }

  private static YapsWorld create(final SubstepRecorder recorder, final boolean arena) {
    var lib = NativeLibraryTestSupport.requireMujoco();
    YapsWorld world =
        arena
            ? YapsWorld.createArena(config(recorder), lib, 1, 1, 0.075, 0.2, List.of())
            : YapsWorld.create(config(recorder), lib);
    recorder.world = world;
    return world;
  }

  /** Places the robot and lets it settle on the carpet. */
  private static void settle(
      final YapsWorld world, final SubstepRecorder recorder, final double yawRad) {
    world.setRobotPose(5.0, 4.0, 0.15, yawRad, true);
    world.setHolonomicDriveTarget(0.0, 0.0, 0.0);
    run(world, 25);
    recorder.samples.clear();
  }

  private static YapsWorldSnapshot run(final YapsWorld world, final int ticks) {
    YapsWorldSnapshot snapshot = world.stepRobotPeriod();
    for (int i = 1; i < ticks; i++) {
      snapshot = world.stepRobotPeriod();
    }
    return snapshot;
  }

  private static double yaw(final YapsWorldSnapshot snapshot) {
    var pose = snapshot.robotPoseBlueOrigin();
    return 2.0 * Math.atan2(pose.qz(), pose.qw());
  }

  private static double peakPlanarAcceleration(final SubstepRecorder recorder) {
    return recorder.samples.stream()
        .mapToDouble(s -> Math.hypot(s.accelXMpsSq(), s.accelYMpsSq()))
        .max()
        .orElseThrow();
  }

  @Test
  void restingChassisReadsOneGravityAndNoRotation() {
    SubstepRecorder recorder = new SubstepRecorder();
    try (YapsWorld world = create(recorder, false)) {
      settle(world, recorder, 0.7);
      BodyFrameImuModel.ImuSample sample = run(world, 1).imuSample();
      assertEquals(GRAVITY, sample.accelZMpsSq(), 0.25);
      assertEquals(0.0, sample.accelXMpsSq(), 0.25);
      assertEquals(0.0, sample.accelYMpsSq(), 0.25);
      assertEquals(0.0, sample.gyroZRadPerSec(), GYRO_TOLERANCE);
    }
  }

  @Test
  void gyroTracksChassisYawRateInBothDirections() {
    for (double target : new double[] {2.0, -2.0}) {
      SubstepRecorder recorder = new SubstepRecorder();
      try (YapsWorld world = create(recorder, false)) {
        settle(world, recorder, 0.0);
        world.setHolonomicDriveTarget(0.0, 0.0, target);
        YapsWorldSnapshot before = run(world, 50);
        YapsWorldSnapshot after = run(world, 1);
        double yawRate = Math.IEEEremainder(yaw(after) - yaw(before), 2.0 * Math.PI) / TICK_SECONDS;
        assertTrue(Math.abs(yawRate) > 1.0, "Robot should be spinning, yawRate=" + yawRate);
        assertEquals(yawRate, after.imuSample().gyroZRadPerSec(), GYRO_TOLERANCE);
        assertEquals(0.0, after.imuSample().gyroXRadPerSec(), GYRO_TOLERANCE);
        assertEquals(0.0, after.imuSample().gyroYRadPerSec(), GYRO_TOLERANCE);
      }
    }
  }

  @Test
  void sidewaysAccelerationAppearsOnBodyYAndIntegratesToChassisSpeed() {
    for (boolean arena : new boolean[] {false, true}) {
      SubstepRecorder recorder = new SubstepRecorder();
      try (YapsWorld world = create(recorder, arena)) {
        // Facing world +Y, so world +X is the robot's right-hand side (body -Y).
        settle(world, recorder, 0.5 * Math.PI);
        world.setHolonomicDriveTarget(3.0, 0.0, 0.0);
        double xBefore = run(world, 10).robotPoseBlueOrigin().xMeters();
        double xAfter = run(world, 1).robotPoseBlueOrigin().xMeters();
        double speed = (xAfter - xBefore) / TICK_SECONDS;
        assertTrue(speed > 1.0, "Robot should be moving, speed=" + speed);

        double bodyX = 0.0;
        double bodyY = 0.0;
        for (BodyFrameImuModel.ImuSample sample : recorder.samples) {
          bodyX += sample.accelXMpsSq() * SUBSTEP_SECONDS;
          bodyY += sample.accelYMpsSq() * SUBSTEP_SECONDS;
        }
        assertEquals(-speed, bodyY, 0.15, "arena=" + arena);
        assertEquals(0.0, bodyX, 0.05, "arena=" + arena);
      }
    }
  }

  @Test
  void teleportDoesNotCreateAnAccelerationSpike() {
    double tractionLimit = SwerveWheelPreset.BILLET_BLUE_NITRILE.staticFrictionLongitudinal();
    for (boolean arena : new boolean[] {false, true}) {
      for (boolean zeroVelocity : new boolean[] {false, true}) {
        SubstepRecorder recorder = new SubstepRecorder();
        try (YapsWorld world = create(recorder, arena)) {
          settle(world, recorder, 0.0);
          world.setHolonomicDriveTarget(3.0, 0.0, 0.0);
          double z = run(world, 40).robotPoseBlueOrigin().zMeters();
          recorder.samples.clear();
          world.setRobotPose(4.0, 5.0, z, 0.0, zeroVelocity);
          run(world, 5);
          double peak = peakPlanarAcceleration(recorder);
          assertTrue(
              peak < tractionLimit * GRAVITY + 0.5,
              "Teleport spike of " + peak + " m/s^2, arena=" + arena + ", zero=" + zeroVelocity);
        }
      }
    }
  }

  @Test
  void worldMotionIsRotatedIntoTiltedBodyFrame() {
    BodyFrameImuModel imu = new BodyFrameImuModel(BodyFrameImuPreset.PIGEON_TWO, 1L);
    double half = Math.sqrt(0.5);
    // Pitched 90 degrees nose down: body X points to world -Z and body Z points to world +X.
    BodyFrameImuModel.ImuSample sample =
        imu.sampleWorldMotion(
            half, 0.0, half, 0.0, 2.0, 3.0, 0.0, 0.1, 0.2, 0.7, SUBSTEP_SECONDS, false);
    assertEquals(-GRAVITY, sample.accelXMpsSq(), 1.0e-9);
    assertEquals(3.0, sample.accelYMpsSq(), 1.0e-9);
    assertEquals(2.0, sample.accelZMpsSq(), 1.0e-9);
    assertEquals(-0.7, sample.gyroXRadPerSec(), 1.0e-9);
    assertEquals(0.2, sample.gyroYRadPerSec(), 1.0e-9);
    assertEquals(0.1, sample.gyroZRadPerSec(), 1.0e-9);
  }
}
