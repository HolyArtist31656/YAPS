// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;
import yaps.spi.HardwareSimulationAdapter;

/** Verifies that module angles steer a voltage-driven robot, with and without MuJoCo. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class SwerveModuleSteeringVoltageDriveTest {

  private static final double LEFT = 0.5 * Math.PI;
  private static final double TRACK_WIDTH_METERS = 0.58;
  private static final double START_X = 4.0;
  private static final double START_Y = 3.0;
  private static final int MODULES = 4;

  private static RobotSimulationConfig.Builder robot() {
    return RobotSimulationConfig.builder()
        .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, TRACK_WIDTH_METERS)
        .withDeterministicSeed(1337L);
  }

  private static YapsWorld open(final RobotSimulationConfig config, final boolean live) {
    YapsWorld world =
        live
            ? YapsWorld.create(config, NativeLibraryTestSupport.requireMujoco())
            : YapsWorld.createHeadless(config);
    world.setRobotPose(START_X, START_Y, 0.15, 0.0, true);
    return world;
  }

  private static TelemetryPose step(final YapsWorld world, final int ticks) {
    for (int tick = 1; tick < ticks; tick++) {
      world.stepRobotPeriod();
    }
    return world.stepRobotPeriod().robotPoseBlueOrigin();
  }

  /** Returns the average X and Y velocity over the next robot period. */
  private static double[] velocity(final YapsWorld world) {
    TelemetryPose before = world.robotPoseBlueOrigin(0);
    TelemetryPose after = step(world, 1);
    return new double[] {
      (after.xMeters() - before.xMeters()) / 0.02, (after.yMeters() - before.yMeters()) / 0.02
    };
  }

  private static void driveAll(final YapsWorld world, final double volts, final double radians) {
    world.setDriveModuleInputs(volts, volts, volts, volts, radians, radians, radians, radians);
  }

  private static double yaw(final TelemetryPose pose) {
    return 2.0 * Math.atan2(pose.qz(), pose.qw());
  }

  private static double metersPerRotorRadian(final RobotSimulationConfig config) {
    return config.wheelRadiusMeters() / config.driveGearRatio();
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void modulesTurnedLeftDriveTheRobotLeft(final boolean live) {
    RobotSimulationConfig config = robot().build();
    try (YapsWorld world = open(config, live)) {
      driveAll(world, 6.0, LEFT);
      TelemetryPose pose = step(world, 50);
      double travel = pose.yMeters() - START_Y;
      assertTrue(travel > 1.0, "travel=" + travel);
      assertEquals(START_X, pose.xMeters(), 0.005);
      assertEquals(0.0, yaw(pose), 0.005);
      for (int module = 0; module < MODULES; module++) {
        double rolled =
            world.driveModuleRotorPositionRadians(module) * metersPerRotorRadian(config);
        assertEquals(travel, rolled, 0.005, "module " + module);
      }
    }
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void modulesOnATangentSpinTheRobotInPlace(final boolean live) {
    RobotSimulationConfig config = robot().build();
    double eighth = 0.25 * Math.PI;
    try (YapsWorld world = open(config, live)) {
      // The left modules point backward and the right ones forward, all counter-clockwise. The
      // front left module does it with its wheel turned around and a negative voltage.
      world.setDriveModuleInputs(-2.0, 2.0, 2.0, 2.0, -eighth, eighth, -3.0 * eighth, -eighth);
      double yaw = 0.0;
      double previous = 0.0;
      for (int tick = 0; tick < 50; tick++) {
        double now = yaw(step(world, 1));
        yaw += Math.IEEEremainder(now - previous, 2.0 * Math.PI);
        previous = now;
      }
      TelemetryPose pose = world.robotPoseBlueOrigin(0);
      assertTrue(yaw > 0.8, "yaw=" + yaw);
      assertEquals(START_X, pose.xMeters(), 0.005);
      assertEquals(START_Y, pose.yMeters(), 0.005);

      double rotor = yaw * TRACK_WIDTH_METERS * Math.sqrt(0.5) / metersPerRotorRadian(config);
      double[] signs = {-1.0, 1.0, 1.0, 1.0};
      for (int module = 0; module < MODULES; module++) {
        assertEquals(
            signs[module] * rotor,
            world.driveModuleRotorPositionRadians(module),
            0.01 * rotor,
            "module " + module);
        assertEquals(signs[module], Math.signum(world.driveModuleRotorVelocityRadPerSec(module)));
      }
    }
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void rotorsFollowTheirOwnCornerWhenStrafingAndTurningAtOnce(final boolean live) {
    RobotSimulationConfig config = robot().build();
    try (YapsWorld world = open(config, live)) {
      // Stronger front modules pull the front of the robot to the left.
      world.setDriveModuleInputs(3.0, 3.0, 2.0, 2.0, LEFT, LEFT, LEFT, LEFT);
      double yaw = yaw(step(world, 25));
      assertTrue(yaw > 0.02 && yaw < 3.0, "yaw=" + yaw);
      double lead =
          world.driveModuleRotorPositionRadians(0) - world.driveModuleRotorPositionRadians(2);
      double expected = yaw * TRACK_WIDTH_METERS / metersPerRotorRadian(config);
      assertEquals(expected, lead, 0.03 * expected + 0.05);
    }
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void turningTheModulesAtSpeedStopsTheOldMotion(final boolean live) {
    try (YapsWorld world = open(robot().build(), live)) {
      driveAll(world, 6.0, 0.0);
      step(world, 30);
      double forward = velocity(world)[0];
      assertTrue(forward > 2.0, "forward=" + forward);

      driveAll(world, 6.0, LEFT);
      TelemetryPose before = world.robotPoseBlueOrigin(0);
      // At 1.1 g the robot needs at least v^2 / (2 * 1.1 g), about 0.2 m, to stop.
      TelemetryPose after = step(world, 25);
      double slide = after.xMeters() - before.xMeters();
      double shortest =
          forward
              * forward
              / (2.0 * 9.80665 * SwerveWheelPreset.BILLET_BLUE_NITRILE.staticFrictionLateral());
      assertTrue(slide > 0.8 * shortest && slide < 2.0 * shortest, "slide=" + slide);
      double[] velocity = velocity(world);
      assertEquals(0.0, velocity[0], 0.05);
      assertTrue(velocity[1] > 1.5, "left=" + velocity[1]);
    }
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void zeroAnglesGiveExactlyTheStraightAheadResults(final boolean live) {
    RobotSimulationConfig config = robot().build();
    try (YapsWorld plain = open(config, live);
        YapsWorld angled = open(config, live)) {
      for (int tick = 0; tick < 60; tick++) {
        // The second half also turns the robot, so the wheels see sideways motion.
        double right = tick < 30 ? 5.0 : 7.0;
        plain.setDriveModuleVoltages(5.0, right, 5.0, right);
        angled.setDriveModuleInputs(5.0, right, 5.0, right, 0.0, 0.0, 0.0, 0.0);
        YapsWorldSnapshot expected = plain.stepRobotPeriod();
        YapsWorldSnapshot actual = angled.stepRobotPeriod();
        assertEquals(expected.robotPoseBlueOrigin(), actual.robotPoseBlueOrigin());
        assertEquals(expected.imuSample(), actual.imuSample());
        assertEquals(expected.batteryVoltageVolts(), actual.batteryVoltageVolts());
        for (int module = 0; module < MODULES; module++) {
          assertEquals(
              plain.driveModuleRotorPositionRadians(module),
              angled.driveModuleRotorPositionRadians(module));
        }
      }
    }
  }

  @ParameterizedTest
  @ValueSource(booleans = {false, true})
  void theLastCommandDecidesBetweenVelocityAndVoltageMode(final boolean live) {
    try (YapsWorld world = open(robot().build(), live)) {
      driveAll(world, 5.0, LEFT);
      step(world, 30);
      assertTrue(velocity(world)[1] > 1.0);

      world.setHolonomicDriveTarget(1.0, 0.0, 0.0);
      step(world, 60);
      double[] tracked = velocity(world);
      assertEquals(1.0, tracked[0], 0.1);
      assertEquals(0.0, tracked[1], 0.05);

      // New angles alone do not leave velocity mode.
      world.setDriveModuleAngles(-LEFT, -LEFT, -LEFT, -LEFT);
      step(world, 10);
      assertEquals(1.0, velocity(world)[0], 0.1);

      // Voltages do, and they use the angles sent in the meantime.
      world.setDriveModuleVoltages(5.0, 5.0, 5.0, 5.0);
      step(world, 30);
      double[] driven = velocity(world);
      assertEquals(0.0, driven[0], 0.05);
      assertTrue(driven[1] < -1.0, "left=" + driven[1]);
    }
  }

  /** Commands a fixed voltage and keeps the latest state it receives. */
  private static final class RecordingAdapter implements HardwareSimulationAdapter {
    private double rotorPosition;
    private double busVoltage;
    private double statorCurrent;
    private double time;

    @Override
    public String adapterName() {
      return "recording";
    }

    @Override
    public double readCommandedOutput(final double simulatedTimeSeconds) {
      return 4.0;
    }

    @Override
    public void publishPhysicsState(
        final double rotorPositionRadians,
        final double rotorVelocityRadPerSec,
        final double busVoltageVolts,
        final double simulatedTimeSeconds) {
      throw new AssertionError("YapsWorld should send the stator current too");
    }

    @Override
    public void publishPhysicsState(
        final double rotorPositionRadians,
        final double rotorVelocityRadPerSec,
        final double busVoltageVolts,
        final double statorCurrentAmps,
        final double simulatedTimeSeconds) {
      rotorPosition = rotorPositionRadians;
      busVoltage = busVoltageVolts;
      statorCurrent = statorCurrentAmps;
      time = simulatedTimeSeconds;
    }
  }

  @Test
  void registeredAdaptersSteerWithTheLatestModuleAngles() {
    RecordingAdapter[] adapters = new RecordingAdapter[MODULES];
    RobotSimulationConfig.Builder builder = robot();
    for (int module = 0; module < MODULES; module++) {
      adapters[module] = new RecordingAdapter();
      builder.withHardwareAdapter(adapters[module]);
    }
    try (YapsWorld world = open(builder.build(), false)) {
      world.setDriveModuleAngles(LEFT, LEFT, LEFT, LEFT);
      YapsWorldSnapshot snapshot = world.stepRobotPeriod();
      for (int tick = 1; tick < 5; tick++) {
        snapshot = world.stepRobotPeriod();
      }
      assertTrue(snapshot.robotPoseBlueOrigin().yMeters() > START_Y + 0.02);
      assertEquals(START_X, snapshot.robotPoseBlueOrigin().xMeters(), 1.0e-9);
      for (int module = 0; module < MODULES; module++) {
        RecordingAdapter adapter = adapters[module];
        assertEquals(world.driveModuleRotorPositionRadians(module), adapter.rotorPosition);
        assertEquals(world.driveModuleStatorCurrentAmps(module), adapter.statorCurrent);
        assertTrue(adapter.statorCurrent > 1.0, "amps=" + adapter.statorCurrent);
        assertEquals(snapshot.batteryVoltageVolts(), adapter.busVoltage);
        assertEquals(world.simulationTimeSeconds(), adapter.time);
        assertEquals(0.1, adapter.time, 1.0e-9);
      }
    }
  }

  @Test
  void rejectedInputsChangeNothing() {
    try (YapsWorld world = open(robot().build(), false)) {
      driveAll(world, 5.0, LEFT);
      assertThrows(IllegalArgumentException.class, () -> driveAll(world, 5.0, Double.NaN));
      assertThrows(
          IllegalArgumentException.class,
          () -> world.setDriveModuleInputs(1.0, 1.0, 1.0, Double.NaN, 0.0, 0.0, 0.0, 0.0));
      assertThrows(
          IllegalArgumentException.class,
          () -> world.setDriveModuleAngles(0.0, 0.0, 0.0, Double.POSITIVE_INFINITY));
      assertThrows(
          IllegalArgumentException.class, () -> world.driveModuleRotorPositionRadians(MODULES));
      TelemetryPose pose = step(world, 25);
      assertEquals(START_X, pose.xMeters(), 1.0e-6);
      assertTrue(pose.yMeters() > START_Y + 0.2);
    }
  }
}
