// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;
import java.util.stream.IntStream;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import yaps.adapters.wpilib.WpilibMotorControllerAdapter;
import yaps.adapters.wpilib.WpilibSwerveSimBridge;
import yaps.core.config.RobotSimConfig;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.runtime.YapsWorld;
import yaps.spi.HardwareSimulationAdapter;

/** Verifies the voltage input and the encoder feedback of {@link SwerveDriveSim}. */
final class SwerveDriveSimTest {

  private static final double[] VOLTS = {3.0, 6.0, 4.0, 5.0};

  /** All numbers that reached a simulated motor controller. */
  private static final class Motor {
    private final List<List<Double>> updates = new ArrayList<>();
    private final MotorSimAdapter adapter;

    private Motor(final int module, final boolean units) {
      this.adapter =
          units
              ? MotorSimAdapter.withUnits(
                  "motor " + module,
                  () -> Volts.of(VOLTS[module]),
                  (position, velocity, battery, current, time) ->
                      updates.add(
                          List.of(
                              position.in(Radians),
                              velocity.in(RadiansPerSecond),
                              battery.in(Volts),
                              current.in(Amps),
                              time.in(Seconds))))
              : new MotorSimAdapter(
                  "motor " + module,
                  () -> VOLTS[module],
                  (position, velocity, battery, current, time) ->
                      updates.add(List.of(position, velocity, battery, current, time)));
    }
  }

  private static List<Motor> motors(final boolean units) {
    return IntStream.range(0, 4).mapToObj(module -> new Motor(module, units)).toList();
  }

  private static SimWorld world(final RobotSimConfig robot) {
    return new SimWorld(new SimWorldConfig(robot).withHeadless(true));
  }

  private static List<MotorSimAdapter> adapters(final List<Motor> motors) {
    return motors.stream().map(motor -> motor.adapter).toList();
  }

  private static RobotSimConfig registered(
      final List<? extends HardwareSimulationAdapter> adapters) {
    return new RobotSimConfig()
        .withDriveAdapters(adapters.get(0), adapters.get(1), adapters.get(2), adapters.get(3));
  }

  private static SwerveDriveSim drive(final SimWorld world, final List<Motor> motors) {
    return new SwerveDriveSim(
        world,
        motors.get(0).adapter,
        motors.get(1).adapter,
        motors.get(2).adapter,
        motors.get(3).adapter);
  }

  @Test
  @SuppressWarnings("deprecation") // Compares with the class that SwerveDriveSim replaces.
  void motorsReceiveTheSameStateAsFromTheEarlierBridge() {
    for (boolean inWorld : new boolean[] {false, true}) {
      List<List<List<Double>>> before = new ArrayList<>();
      List<WpilibMotorControllerAdapter> beforeMotors = new ArrayList<>();
      for (int module = 0; module < 4; module++) {
        double volts = VOLTS[module];
        List<List<Double>> updates = new ArrayList<>();
        before.add(updates);
        beforeMotors.add(
            new WpilibMotorControllerAdapter(
                "motor " + module,
                () -> volts,
                (position, velocity, battery, current, time) ->
                    updates.add(List.of(position, velocity, battery, current, time))));
      }
      List<Motor> after = motors(false);
      RobotSimConfig beforeRobot = inWorld ? registered(beforeMotors) : new RobotSimConfig();
      RobotSimConfig afterRobot = inWorld ? registered(adapters(after)) : new RobotSimConfig();
      List<Double> bridgeVolts = new ArrayList<>();
      List<Double> driveVolts = new ArrayList<>();
      try (WpilibSwerveSimBridge bridge =
              new WpilibSwerveSimBridge(
                  YapsWorld.createHeadless(beforeRobot.toImmutableConfig()),
                  beforeMotors.get(0),
                  beforeMotors.get(1),
                  beforeMotors.get(2),
                  beforeMotors.get(3),
                  bridgeVolts::add,
                  pose -> {});
          SimWorld world = world(afterRobot)) {
        SwerveDriveSim drive =
            drive(world, after)
                .withBatteryVoltageConsumer(voltage -> driveVolts.add(voltage.in(Volts)));
        for (int i = 0; i < 50; i++) {
          Rotation2d angle = Rotation2d.fromDegrees(3.0 * i);
          bridge.setModuleAngles(angle, angle, angle, angle);
          drive.setModuleAngles(angle, angle, angle, angle);
          var expected = bridge.update();
          drive.simIterate();
          assertEquals(expected, world.getSnapshot());
        }
      }
      for (int module = 0; module < 4; module++) {
        assertEquals(before.get(module), after.get(module).updates);
        // The world updates registered motors at 250 Hz, the drive all others at 50 Hz.
        assertEquals(inWorld ? 250 : 50, after.get(module).updates.size());
      }
      assertEquals(bridgeVolts, driveVolts);
    }
  }

  @Test
  void adaptersWithUnitsReceiveTheSameNumbers() {
    List<Motor> plain = motors(false);
    List<Motor> units = motors(true);
    try (SimWorld first = world(new RobotSimConfig());
        SimWorld second = world(new RobotSimConfig())) {
      SwerveDriveSim firstDrive = drive(first, plain);
      SwerveDriveSim secondDrive = drive(second, units);
      for (int i = 0; i < 25; i++) {
        firstDrive.simIterate();
        secondDrive.simIterate();
      }
    }
    for (int module = 0; module < 4; module++) {
      assertEquals(plain.get(module).updates, units.get(module).updates);
      List<Double> last = units.get(module).updates.getLast();
      assertTrue(last.get(0) > 1.0, "position " + last.get(0));
      assertTrue(last.get(1) > 10.0, "velocity " + last.get(1));
      assertEquals(0.5, last.get(4), 1.0e-9);
    }
  }

  @Test
  void angleSuppliersSteerOnEveryIteration() {
    Rotation2d[] angle = {Rotation2d.ZERO};
    try (SimWorld world = world(new RobotSimConfig())) {
      SwerveDriveSim drive =
          drive(world, motors(false))
              .withModuleAngles(() -> angle[0], () -> angle[0], () -> angle[0], () -> angle[0]);
      Pose2d start = world.getSimPose();
      for (int i = 0; i < 25; i++) {
        drive.simIterate();
      }
      Pose2d straight = world.getSimPose();
      // The robot faces the red wall, which is toward -X.
      assertTrue(straight.getX() < start.getX() - 0.2, "x = " + straight.getX());

      angle[0] = Rotation2d.fromDegrees(90.0);
      for (int i = 0; i < 50; i++) {
        drive.simIterate();
      }
      double before = straight.getRotation().getRadians();
      Pose2d end = world.getSimPose();
      double left =
          -Math.sin(before) * (end.getX() - straight.getX())
              + Math.cos(before) * (end.getY() - straight.getY());
      assertTrue(left > 0.4, "left " + left);
    }
  }

  @Test
  void aMotorRegisteredForAnotherModuleIsRejected() {
    List<Motor> motors = motors(false);
    List<Motor> swapped = List.of(motors.get(1), motors.get(0), motors.get(2), motors.get(3));
    try (SimWorld world = world(registered(adapters(swapped)))) {
      String message =
          String.valueOf(
              assertThrows(IllegalArgumentException.class, () -> drive(world, motors))
                  .getMessage());
      assertTrue(message.contains("front left motor 'motor 0' is the front right"), message);
    }
  }

  @Test
  void aVoltageThatIsNotFiniteCountsAsZero() {
    MotorSimAdapter broken = new MotorSimAdapter("broken", () -> Double.NaN, (p, v, b, c, t) -> {});
    assertEquals(0.0, broken.readCommandedOutput(0.0));
    try (SimWorld world = world(new RobotSimConfig())) {
      new SwerveDriveSim(world, broken, broken, broken, broken).simIterate();
      assertTrue(Double.isFinite(world.getSimPose().getX()));
    }
  }
}
