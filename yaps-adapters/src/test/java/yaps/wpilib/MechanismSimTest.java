// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Volts;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;
import java.util.stream.IntStream;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import yaps.core.config.RobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.scene.RobotModel;

/** Verifies mechanism motors that get their voltage from robot code. */
final class MechanismSimTest {

  private static final DCMotor KRAKEN = DCMotor.getKrakenX60Foc(1);
  private static final double REDUCTION = 10.0;
  private static final double DRUM_RADIUS_METERS = 0.02286;
  private static final double CARRIAGE_KG = 5.0;
  private static final double ROTOR_KG = 14.136;

  private static final String ROBOT =
      """
      <mujoco>
        <worldbody>
          <body name="robot">
            <freejoint/>
            <geom type="box" size="0.38 0.38 0.05" pos="0 0 0.12" mass="45"/>
            <body name="elevator" pos="0 0 0.2">
              <joint name="elevator_joint" type="slide" axis="0 0 1" armature="14.136"
                  range="0 2" limited="true"/>
              <geom type="box" size="0.05 0.2 0.05" mass="5" contype="0" conaffinity="0"/>
            </body>
            <body name="wrist" pos="0.2 0 0.3">
              <joint name="wrist_joint" type="hinge" axis="0 1 0" armature="0.1"/>
              <geom type="sphere" size="0.02" mass="0.1" contype="0" conaffinity="0"/>
            </body>
          </body>
        </worldbody>
        <actuator>ACTUATOR</actuator>
      </mujoco>
      """;

  @TempDir private Path folder;

  @BeforeEach
  void requireMujoco() {
    Path library = Path.of(System.getProperty("yaps.native.library", "missing"));
    Assumptions.assumeTrue(Files.isRegularFile(library), "needs MuJoCo");
  }

  private RobotSimConfig robot() throws IOException {
    return robot("<motor name=\"elevator_motor\" joint=\"elevator_joint\"/>");
  }

  private RobotSimConfig robot(final String actuator) throws IOException {
    Path mjcf = Files.writeString(folder.resolve("robot.xml"), ROBOT.replace("ACTUATOR", actuator));
    return new RobotSimConfig()
        .withTrackWidth(Meters.of(0.6))
        .withRobotModel(RobotModel.fromMjcf(mjcf, "robot"));
  }

  private static SimWorld world(final RobotSimConfig robot) {
    return new SimWorld(new SimWorldConfig(robot).withNativeRequired(true));
  }

  private static MechanismMotor elevator(final int motors) {
    return MechanismMotor.slide(
        "elevator_motor",
        "elevator_joint",
        DCMotor::getKrakenX60Foc,
        motors,
        REDUCTION,
        Meters.of(DRUM_RADIUS_METERS));
  }

  @Test
  void elevatorMatchesASeparateCalculation() throws IOException {
    MechanismMotor elevator = elevator(1);
    elevator.setVoltage(4.0);
    try (SimWorld world = world(robot().withMechanisms(elevator))) {
      double rotorPerMeter = REDUCTION / DRUM_RADIUS_METERS;
      double height = 0.0;
      double speed = 0.0;
      for (int loop = 0; loop < 50; loop++) {
        for (int i = 0; i < 2000; i++) {
          double amps = Math.min(120.0, KRAKEN.getCurrent(speed * rotorPerMeter, 4.0));
          double force = KRAKEN.getTorque(amps) * rotorPerMeter - CARRIAGE_KG * 9.81;
          speed += force / (CARRIAGE_KG + ROTOR_KG) * 1e-5;
          height += speed * 1e-5;
        }
        world.simIterate();
        assertEquals(height, world.getRobot(0).getJointPosition("elevator_joint"), 0.003);
      }
      assertTrue(height > 0.2, "the elevator should have moved, but is at " + height);
      assertEquals(height * rotorPerMeter, elevator.getState().rotorPositionRad(), 1.5);
    }
  }

  @Test
  void adapterSuppliesTheVoltageAndGetsTheRotorBack() throws IOException {
    double[] rotor = new double[1];
    MechanismMotor elevator =
        elevator(1)
            .withAdapter(
                new MotorSimAdapter(
                    "elevator",
                    () -> 2.0,
                    (position, velocity, battery, current, time) -> rotor[0] = position));
    try (SimWorld world = world(robot().withMechanisms(elevator))) {
      for (int i = 0; i < 25; i++) {
        world.simIterate();
      }
      assertTrue(rotor[0] > 10.0, "the rotor should have turned, but is at " + rotor[0]);
      assertEquals(elevator.getState().rotorPositionRad(), rotor[0]);
      assertEquals(2.0, elevator.getState().appliedVolts());
      assertEquals(
          world.getRobot(0).getJointPosition("elevator_joint") * REDUCTION / DRUM_RADIUS_METERS,
          rotor[0],
          1e-9);
    }
  }

  @Test
  void eachMotorIsLimitedTo120AmpsByDefault() throws IOException {
    assertEquals(120.0, stalledAmps(elevator(1)), 1e-6);
    assertEquals(240.0, stalledAmps(elevator(2)), 1e-6);
    assertEquals(80.0, stalledAmps(elevator(2).withStatorCurrentLimit(Amps.of(40.0))), 1e-6);
  }

  @Test
  void theLimitAlsoHoldsWhileBraking() throws IOException {
    MechanismMotor elevator = elevator(1).withStatorCurrentLimit(Amps.of(30.0));
    elevator.readCommand(1.0, 0.0);
    elevator.step(12.0, 1.0);
    elevator.publishState(0.0, 1.0, 12.0, 0.0);
    assertEquals(-30.0, elevator.getState().statorCurrentAmps(), 1e-6);
    assertTrue(elevator.supplyCurrentAmps(12.0, 1.0) < 0.0, "braking should return energy");
  }

  /** Pushes the elevator onto its lower end, where it cannot move. */
  private double stalledAmps(final MechanismMotor elevator) throws IOException {
    elevator.setVoltage(-12.0);
    try (SimWorld world = world(robot().withMechanisms(elevator))) {
      for (int i = 0; i < 10; i++) {
        world.simIterate();
      }
      return -elevator.getState().statorCurrentAmps();
    }
  }

  @Test
  void aLoadedMechanismDrainsTheBattery() throws IOException {
    double idle = batteryVoltsWhilePushing(0.0);
    double loaded = batteryVoltsWhilePushing(-12.0);
    assertTrue(loaded < idle - 0.3, "idle " + idle + " V, loaded " + loaded + " V");
  }

  private double batteryVoltsWhilePushing(final double volts) throws IOException {
    MechanismMotor elevator = elevator(2);
    elevator.setVoltage(volts);
    try (SimWorld world = world(robot().withMechanisms(elevator))) {
      for (int i = 0; i < 25; i++) {
        world.simIterate();
      }
      return world.getBatteryVoltage().in(Volts);
    }
  }

  @Test
  void aBrownoutCutsTheOutput() throws IOException {
    MechanismMotor elevator = elevator(1);
    elevator.setVoltage(-12.0);
    RobotSimConfig robot = robot().withMechanisms(elevator).withBrownoutVoltage(Volts.of(20.0));
    try (SimWorld world = world(robot)) {
      world.simIterate();
      assertEquals(0.0, elevator.getState().appliedVolts(), 1e-9);
    }
  }

  @Test
  void drivesTheSameWithAnIdleMechanism() throws IOException {
    assertEquals(driveForTwoSeconds(robot()), driveForTwoSeconds(robot().withMechanisms()), 0.0);
    // The controller of an idle motor still takes 0.05 A, and the carriage does not move.
    assertEquals(
        driveForTwoSeconds(robot()), driveForTwoSeconds(robot().withMechanisms(elevator(1))), 1e-2);
  }

  private static double driveForTwoSeconds(final RobotSimConfig config) {
    List<MotorSimAdapter> motors =
        IntStream.range(0, 4)
            .mapToObj(i -> new MotorSimAdapter("drive " + i, () -> 3.0, (p, v, b, c, t) -> {}))
            .toList();
    config.withDriveAdapters(motors.get(0), motors.get(1), motors.get(2), motors.get(3));
    try (SimWorld world = world(config)) {
      SwerveDriveSim swerve =
          new SwerveDriveSim(world, motors.get(0), motors.get(1), motors.get(2), motors.get(3));
      swerve.setModuleAngles(Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO, Rotation2d.ZERO);
      double start = world.getSimPose().getX();
      for (int i = 0; i < 100; i++) {
        swerve.simIterate();
      }
      double driven = Math.abs(world.getSimPose().getX() - start);
      assertTrue(driven > 0.5, "the robot should have driven, but moved " + driven + " m");
      return driven;
    }
  }

  @Test
  void theStepListenerRunsEveryMillisecond() throws IOException {
    List<Double> times = new ArrayList<>();
    try (SimWorld world = world(robot().withStepListener(times::add))) {
      world.simIterate();
    }
    assertEquals(20, times.size());
    assertEquals(0.001, times.getFirst(), 1e-12);
    assertEquals(0.020, times.getLast(), 1e-12);
  }

  @Test
  void realTimeDoesNotRunAheadOfTheClock() throws Exception {
    AtomicReference<Double> simulatedSeconds = new AtomicReference<>(0.0);
    CountDownLatch halfSecond = new CountDownLatch(1);
    MechanismMotor elevator =
        elevator(1)
            .withAdapter(
                new MotorSimAdapter(
                    "elevator",
                    () -> 4.0,
                    (position, velocity, battery, current, time) -> {
                      simulatedSeconds.set(time);
                      if (time >= 0.5) {
                        halfSecond.countDown();
                      }
                    }));
    SimWorldConfig config =
        new SimWorldConfig(robot().withMechanisms(elevator)).withNativeRequired(true);

    long start = System.nanoTime();
    Thread thread = MechanismSim.startRealTime(config, SimWorld::simIterate);
    try {
      assertTrue(halfSecond.await(20, TimeUnit.SECONDS), "stopped at " + simulatedSeconds.get());
      double wallSeconds = (System.nanoTime() - start) * 1e-9;
      assertTrue(wallSeconds > 0.45, "0.5 s of simulation took only " + wallSeconds + " s");
      assertTrue(elevator.getState().rotorPositionRad() > 1.0);
    } finally {
      thread.interrupt();
      thread.join(5000);
    }
    assertFalse(thread.isAlive(), "interrupting the thread should stop it");
  }

  @Test
  void actuatorsThatWouldChangeTheForceAreRejected() throws IOException {
    assertRejected("<position name='elevator_motor' joint='elevator_joint'/>", "not a <motor>");
    assertRejected("<velocity name='elevator_motor' joint='elevator_joint'/>", "not a <motor>");
    assertRejected("<motor name='elevator_motor' joint='elevator_joint' gear='2'/>", "gear=");
    assertRejected("<motor name='elevator_motor' joint='wrist_joint'/>", "'wrist_joint'");
    assertRejected("<motor name='typo' joint='elevator_joint'/>", "no actuator named");
  }

  @Test
  void aGeneralActuatorThatActsAsAMotorIsAccepted() throws IOException {
    RobotSimConfig robot = robot("<general name='elevator_motor' joint='elevator_joint'/>");
    try (SimWorld world = world(robot.withMechanisms(elevator(1)))) {
      world.simIterate();
    }
  }

  private void assertRejected(final String actuator, final String reason) throws IOException {
    RobotSimConfig robot = robot(actuator).withMechanisms(elevator(1));
    IllegalArgumentException problem =
        assertThrows(IllegalArgumentException.class, () -> world(robot).close());
    assertTrue(problem.toString().contains(reason), problem.toString());
  }

  @Test
  void otherMistakesAreReported() throws IOException {
    RobotSimConfig twice = robot().withMechanisms(elevator(1), elevator(1));
    assertThrows(IllegalArgumentException.class, () -> world(twice).close());
    RobotSimConfig noModel = new RobotSimConfig().withMechanisms(elevator(1));
    assertThrows(RobotSimConfigurationException.class, () -> world(noModel).close());
    assertThrows(IllegalArgumentException.class, () -> elevator(0));
    MechanismMotor motor = elevator(1);
    assertThrows(IllegalArgumentException.class, () -> motor.withStatorCurrentLimit(Amps.of(0.0)));
  }
}
