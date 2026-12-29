// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import yaps.core.config.RobotSimConfig;
import yaps.core.config.TankRobotSimConfig;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;

/** Verifies the voltage input and the encoder feedback of {@link TankDriveSim}. */
final class TankDriveSimTest {

  /** A motor with a constant voltage that keeps all numbers it receives. */
  private static final class Motor {
    private final List<List<Double>> updates = new ArrayList<>();
    private final MotorSimAdapter adapter;

    private Motor(final String name, final double volts) {
      this.adapter =
          new MotorSimAdapter(
              name,
              () -> volts,
              (position, velocity, battery, current, time) ->
                  updates.add(List.of(position, velocity, battery, current, time)));
    }
  }

  private static TankRobotSimConfig robot() {
    return new TankRobotSimConfig().withMass(Kilograms.of(42.0));
  }

  private static SimWorld world(final RobotSimConfig robot) {
    return new SimWorld(new SimWorldConfig(robot).withHeadless(true));
  }

  @Test
  void theVoltagesDriveAndTheMotorsReceiveTheirState() {
    for (boolean inWorld : new boolean[] {false, true}) {
      Motor left = new Motor("left", 4.0);
      Motor right = new Motor("right", 6.0);
      List<Double> battery = new ArrayList<>();
      TankRobotSimConfig robot =
          inWorld ? robot().withDriveAdapters(left.adapter, right.adapter) : robot();
      try (SimWorld world = world(robot)) {
        TankDriveSim drive =
            new TankDriveSim(world, left.adapter, right.adapter)
                .withBatteryVoltageConsumer(voltage -> battery.add(voltage.in(Volts)));
        Pose2d start = world.getSimPose();
        for (int i = 0; i < 50; i++) {
          drive.simIterate();
        }
        Pose2d end = world.getSimPose();
        assertTrue(end.getTranslation().getDistance(start.getTranslation()) > 0.5);
        assertTrue(end.getRotation().minus(start.getRotation()).getDegrees() > 1.0);
      }
      // The world updates registered motors at 250 Hz, the drive all others at 50 Hz.
      assertEquals(inWorld ? 250 : 50, left.updates.size());
      assertEquals(50, battery.size());
      List<Double> last = right.updates.getLast();
      assertTrue(last.get(0) > left.updates.getLast().get(0), "position " + last);
      assertTrue(last.get(1) > 10.0, "velocity " + last);
      assertEquals(1.0, last.get(4), 1.0e-9);
    }
  }

  @Test
  void swappedMotorsAreRejected() {
    Motor left = new Motor("left", 4.0);
    Motor right = new Motor("right", 6.0);
    try (SimWorld world = world(robot().withDriveAdapters(right.adapter, left.adapter))) {
      String message =
          String.valueOf(
              assertThrows(
                      IllegalArgumentException.class,
                      () -> new TankDriveSim(world, left.adapter, right.adapter))
                  .getMessage());
      assertTrue(message.contains("in the same order: left, right"), message);
    }
  }

  @Test
  void aSwerveRobotIsRejected() {
    Motor motor = new Motor("motor", 4.0);
    try (SimWorld world = world(new RobotSimConfig())) {
      TankDriveSim drive = new TankDriveSim(world, motor.adapter, motor.adapter);
      String message =
          String.valueOf(assertThrows(IllegalStateException.class, drive::simIterate).getMessage());
      assertTrue(message.contains("TankRobotSimConfig"), message);
    }
  }

  @Test
  void aVoltageThatIsNotFiniteCountsAsZero() {
    MotorSimAdapter broken = new MotorSimAdapter("broken", () -> Double.NaN, (p, v, b, c, t) -> {});
    try (SimWorld world = world(robot())) {
      new TankDriveSim(world, broken, broken).simIterate();
      assertTrue(Double.isFinite(world.getSimPose().getX()));
    }
  }
}
