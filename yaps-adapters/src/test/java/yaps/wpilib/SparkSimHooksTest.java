// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.sim.REVSim;
import com.revrobotics.spark.SparkSim;
import java.util.List;
import java.util.stream.IntStream;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.units.measure.Current;
import yaps.core.config.SwerveRobotSimConfig;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;

/** Verifies what {@link SparkSimHooks} sends to REVLib, with stand-ins for REVLib's classes. */
final class SparkSimHooksTest {

  /** Stands for REVLib's SparkMaxSim and SparkFlexSim, which extend SparkSim. */
  private static final class SparkMaxSim extends SparkSim {}

  @BeforeEach
  void forgetEarlierCalls() {
    REVSim.CALLS.clear();
    REVSim.LOADS.clear();
  }

  private static List<SparkSim> sparks() {
    return IntStream.range(0, 4).<SparkSim>mapToObj(module -> new SparkMaxSim()).toList();
  }

  private static List<MotorSimAdapter> connect(final List<SparkSim> sparks) {
    SparkSimHooks hooks = new SparkSimHooks(new SparkSimConfig());
    return IntStream.range(0, 4)
        .mapToObj(module -> hooks.connect("motor " + module, sparks.get(module)))
        .toList();
  }

  private static SwerveDriveSim drive(final SimWorld world, final List<MotorSimAdapter> motors) {
    return new SwerveDriveSim(world, motors.get(0), motors.get(1), motors.get(2), motors.get(3));
  }

  private static SimWorld world(final SwerveRobotSimConfig robot) {
    return new SimWorld(new SimWorldConfig(robot).withHeadless(true));
  }

  @Test
  void defaultsAreTheSameInEveryRun() {
    new SparkSimHooks(new SparkSimConfig());
    assertEquals(List.of("autoWrite false", "fidelity kInstant", "seed 2026"), REVSim.CALLS);
  }

  @Test
  void settingsReachRevLib() {
    SparkSimConfig config =
        new SparkSimConfig()
            .withBusFidelity(SparkSimConfig.BusFidelity.REALISTIC)
            .withNoiseSeed(7L)
            .withTemperatureSim(true);
    SparkSim spark = new SparkMaxSim();
    new SparkSimHooks(config).connect("shooter", spark);
    assertEquals(List.of("autoWrite false", "fidelity kRealistic", "seed 7"), REVSim.CALLS);
    assertEquals(List.of("temperature true", "iterate"), spark.calls);
  }

  @Test
  void connectingStopsTheMotorModelOfRevLibAndReadsTheVoltage() {
    SparkSim spark = new SparkMaxSim();
    spark.appliedVolts = 3.0;
    MotorSimAdapter motor = new SparkSimHooks(new SparkSimConfig()).connect("front left", spark);
    assertEquals(List.of("temperature false", "iterate"), spark.calls);
    assertEquals("front left", motor.adapterName());
    assertEquals(3.0, motor.readCommandedOutput(0.0));
  }

  @Test
  void theBatteryVoltageArrivesBeforeTheMotion() {
    SparkSim spark = new SparkMaxSim();
    MotorSimAdapter motor = new SparkSimHooks(new SparkSimConfig()).connect("front left", spark);
    spark.calls.clear();
    spark.appliedVolts = -4.5;
    motor.publishPhysicsState(4.0 * Math.PI, 30.0, 11.2, 25.0, 0.02);
    assertEquals(List.of("setBusVoltage", "iterate"), spark.calls);
    assertEquals(11.2, spark.busVolts);
    assertEquals(2.0, spark.positionRotations, 1.0e-12);
    assertEquals(30.0, spark.velocityRadPerSec, 1.0e-12);
    assertEquals(-4.5, motor.readCommandedOutput(0.02));
  }

  @Test
  void sparksDriveTheRobotAndTheirEncodersFollow() {
    for (boolean inWorld : new boolean[] {false, true}) {
      List<SparkSim> sparks = sparks();
      sparks.forEach(spark -> spark.appliedVolts = 6.0);
      List<MotorSimAdapter> motors = connect(sparks);
      SwerveRobotSimConfig robot = new SwerveRobotSimConfig();
      if (inWorld) {
        robot.withDriveAdapters(motors.get(0), motors.get(1), motors.get(2), motors.get(3));
      }
      try (SimWorld world = world(robot)) {
        double start = world.getSimPose().getX();
        SwerveDriveSim drive = drive(world, motors);
        for (int i = 0; i < 50; i++) {
          drive.simIterate();
        }
        assertTrue(start - world.getSimPose().getX() > 0.5, "at " + world.getSimPose());
        for (int module = 0; module < 4; module++) {
          SparkSim spark = sparks.get(module);
          assertEquals(
              world.getRobot(0).getDriveRotorPosition(module).in(Rotations),
              spark.positionRotations,
              1.0e-9);
          assertEquals(
              world.getRobot(0).getDriveRotorVelocity(module).in(RadiansPerSecond),
              spark.velocityRadPerSec,
              1.0e-9);
          assertEquals(world.getBatteryVoltage().in(Volts), spark.busVolts, 1.0e-9);
          assertTrue(spark.busVolts < 12.6, "battery at " + spark.busVolts + " V");
        }
      }
    }
  }

  @Test
  void aLoadIsRemovedWhenItsHandleCloses() throws Exception {
    SparkSimHooks hooks = new SparkSimHooks(new SparkSimConfig());
    Current current = Amps.of(12.0);
    try (AutoCloseable load = hooks.addLoad(() -> current)) {
      assertTrue(load instanceof REVSim.Load);
      assertEquals(1, REVSim.LOADS.size());
      assertEquals(12.0, REVSim.LOADS.getFirst().get().in(Amps));
    }
    assertEquals(0, REVSim.LOADS.size());
  }

  @Test
  void aWrongObjectIsRefusedWithTheNameOfTheMotor() {
    SparkSimHooks hooks = new SparkSimHooks(new SparkSimConfig());
    IllegalArgumentException refused =
        assertThrows(IllegalArgumentException.class, () -> hooks.connect("back left", "spark"));
    assertTrue(String.valueOf(refused.getMessage()).contains("back left"), refused.getMessage());
    assertTrue(
        String.valueOf(refused.getMessage()).contains("java.lang.String"), refused.getMessage());
  }

  @Test
  void withoutRevLibTheMessageSaysWhatToAdd() {
    IllegalStateException missing =
        assertThrows(
            IllegalStateException.class,
            () -> new SparkSimHooks(new SparkSimConfig(), ClassLoader.getPlatformClassLoader()));
    assertTrue(
        String.valueOf(missing.getMessage()).contains("REVLib 2027.0.0-beta-1"),
        missing.getMessage());
    assertEquals(List.of(), REVSim.CALLS);
  }
}
