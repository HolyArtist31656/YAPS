// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeFalse;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import first.robot.Robot.DriveMode;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.networktables.NetworkTableInstance;

/** Runs the example robot as {@code Main} does, without waiting for real time. */
final class RobotTest {

  /** Ten seconds, which is enough for one lap and the flight of the FUEL. */
  private static final int LOOPS = 500;

  /** What happened during the test. */
  private static final class Drive {
    private double smallestX = Double.POSITIVE_INFINITY;
    private double largestHeight;
    private double lowestVoltage = Double.POSITIVE_INFINITY;

    private void record(final Robot robot) {
      Pose3d pose = robot.world().getSimPose3d();
      smallestX = Math.min(smallestX, pose.getX());
      largestHeight = Math.max(largestHeight, pose.getZ());
      lowestVoltage = Math.min(lowestVoltage, robot.world().getBatteryVoltage().in(Volts));
    }
  }

  private static Drive runFor(final int loops, final Robot robot) {
    Drive drive = new Drive();
    for (int i = 0; i < loops; i++) {
      robot.autonomousPeriodic();
      robot.simulationPeriodic();
      drive.record(robot);
    }
    return drive;
  }

  private static void assertOneLap(final Robot robot, final Drive drive) {
    assertAll(
        () -> assertEquals(0.02 * LOOPS, robot.world().getSimulationTime().in(Seconds), 1e-6),
        () -> assertTrue(drive.smallestX < 1.97, "Robot did not pass the Hub"),
        () -> assertTrue(drive.lowestVoltage < 12.0, "Driving did not load the battery"),
        () -> assertEquals(1, robot.shotCount()));
  }

  @ParameterizedTest
  @EnumSource(DriveMode.class)
  void drivesOneLapWithoutMujoco(final DriveMode mode) {
    try (Robot robot = new Robot(mode, true)) {
      Drive drive = runFor(LOOPS, robot);
      assertFalse(robot.world().isNativePhysicsActive());
      assertOneLap(robot, drive);
    }
  }

  @ParameterizedTest
  @EnumSource(DriveMode.class)
  void climbsTheBumpsAndScoresWithMujoco(final DriveMode mode) {
    assumeFalse(
        System.getProperty("yaps.native.library", "").isBlank(),
        "Pass -Dyaps.native.library=<path> to run this test");
    try (Robot robot = new Robot(mode)) {
      Drive drive = runFor(LOOPS, robot);
      assertTrue(robot.world().isNativePhysicsActive(), "MuJoCo did not load");
      assertOneLap(robot, drive);
      assertTrue(drive.largestHeight > 0.1, "Robot did not climb a Bump");
      assertEquals(1, robot.scoreCount());
    }
  }

  @Test
  void publishesTheRobotPose() {
    try (Robot robot = new Robot(DriveMode.CHASSIS_SPEEDS, true)) {
      runFor(5, robot);
      assertTrue(NetworkTableInstance.getDefault().getTopic("/YAPS/RobotPoseCenterRed").exists());
    }
  }
}
