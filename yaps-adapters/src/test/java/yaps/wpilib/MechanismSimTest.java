// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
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
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.scene.RobotModel;
import yaps.spi.HardwareSimulationAdapter;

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
          </body>
        </worldbody>
        <actuator><motor name="elevator_motor" joint="elevator_joint"/></actuator>
      </mujoco>
      """;

  @TempDir private Path folder;

  @BeforeEach
  void requireMujoco() {
    Path library = Path.of(System.getProperty("yaps.native.library", "missing"));
    Assumptions.assumeTrue(Files.isRegularFile(library), "needs MuJoCo");
  }

  private RobotSimConfig robot() throws IOException {
    Path mjcf = Files.writeString(folder.resolve("robot.xml"), ROBOT);
    return new RobotSimConfig()
        .withTrackWidth(Meters.of(0.6))
        .withRobotModel(RobotModel.fromMjcf(mjcf, "robot"));
  }

  private static SimWorld world(final RobotSimConfig robot) {
    return new SimWorld(new SimWorldConfig(robot).withNativeRequired(true));
  }

  private static MechanismMotor elevator(final String joint) {
    return MechanismMotor.slide(
        "elevator_motor", joint, KRAKEN, REDUCTION, Meters.of(DRUM_RADIUS_METERS));
  }

  @Test
  void elevatorMatchesASeparateCalculation() throws IOException {
    MechanismMotor elevator = elevator("elevator_joint");
    MechanismSim mechanisms = new MechanismSim(elevator);
    try (SimWorld world = world(mechanisms.configure(robot()))) {
      elevator.setVoltage(4.0);
      mechanisms.attach(world);

      double rotorPerMeter = REDUCTION / DRUM_RADIUS_METERS;
      double height = 0.0;
      double speed = 0.0;
      for (int loop = 0; loop < 50; loop++) {
        for (int i = 0; i < 2000; i++) {
          double amps = KRAKEN.getCurrent(speed * rotorPerMeter, 4.0);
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
        elevator("elevator_joint")
            .withAdapter(
                new MotorSimAdapter(
                    "elevator",
                    () -> 4.0,
                    (position, velocity, battery, current, time) -> rotor[0] = position));
    MechanismSim mechanisms = new MechanismSim(elevator);
    try (SimWorld world = world(mechanisms.configure(robot()))) {
      mechanisms.attach(world);
      for (int i = 0; i < 25; i++) {
        world.simIterate();
      }
      assertTrue(rotor[0] > 10.0, "the rotor should have turned, but is at " + rotor[0]);
      assertEquals(elevator.getState().rotorPositionRad(), rotor[0]);
      assertEquals(4.0, elevator.getState().appliedVolts());
    }
  }

  @Test
  void driveIsTheSameWithAndWithoutMechanisms() throws IOException {
    assertEquals(driveForTwoSeconds(false), driveForTwoSeconds(true), 1e-9);
  }

  private double driveForTwoSeconds(final boolean withMechanisms) throws IOException {
    List<MotorSimAdapter> motors =
        IntStream.range(0, 4)
            .mapToObj(i -> new MotorSimAdapter("drive " + i, () -> 3.0, (p, v, b, c, t) -> {}))
            .toList();
    MechanismSim mechanisms = new MechanismSim();
    RobotSimConfig config =
        withMechanisms
            ? mechanisms.configure(
                robot(), motors.get(0), motors.get(1), motors.get(2), motors.get(3))
            : robot().withDriveAdapters(motors.get(0), motors.get(1), motors.get(2), motors.get(3));
    try (SimWorld world = world(config)) {
      if (withMechanisms) {
        mechanisms.attach(world);
      }
      List<HardwareSimulationAdapter> drive = world.getRobot(0).getDriveAdapters();
      SwerveDriveSim swerve =
          new SwerveDriveSim(world, drive.get(0), drive.get(1), drive.get(2), drive.get(3));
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
  void realTimeDoesNotRunAheadOfTheClock() throws Exception {
    AtomicReference<Double> simulatedSeconds = new AtomicReference<>(0.0);
    CountDownLatch halfSecond = new CountDownLatch(1);
    MechanismMotor elevator =
        elevator("elevator_joint")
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
    MechanismSim mechanisms = new MechanismSim(elevator);
    RobotSimConfig robot = mechanisms.configure(robot());

    long start = System.nanoTime();
    Thread thread = mechanisms.startRealTime(() -> world(robot), SimWorld::simIterate);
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
  void mistakesAreReported() throws IOException {
    try (SimWorld world = world(robot())) {
      MechanismSim notConfigured = new MechanismSim(elevator("elevator_joint"));
      assertThrows(IllegalStateException.class, () -> notConfigured.attach(world));
    }
    MechanismSim wrongName = new MechanismSim(elevator("typo"));
    try (SimWorld world = world(wrongName.configure(robot()))) {
      assertThrows(IllegalArgumentException.class, () -> wrongName.attach(world));
    }
  }
}
