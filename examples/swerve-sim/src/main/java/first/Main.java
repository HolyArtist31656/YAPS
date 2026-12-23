// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first;

import first.robot.Robot;
import first.robot.Robot.DriveMode;
import java.lang.System.Logger;
import java.lang.System.Logger.Level;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Starts the example robot and runs it in real time until you press Ctrl+C.
 *
 * <p>This class does the job that {@code RobotBase.startRobot(Robot::new)} and {@code TimedRobot}
 * have in a robot project: it starts NetworkTables and calls the robot every 20 ms.
 */
public final class Main {

  private static final Logger LOGGER = System.getLogger(Main.class.getName());
  private static final long LOOP_NANOS = TimeUnit.MILLISECONDS.toNanos(20);

  private Main() {}

  /**
   * Runs the example.
   *
   * @param args {@code voltage} drives with motor voltages; without it, the robot follows chassis
   *     speeds
   * @throws InterruptedException if the program stops while it waits for the next loop
   */
  public static void main(final String... args) throws InterruptedException {
    DriveMode mode =
        List.of(args).contains("voltage") ? DriveMode.MOTOR_VOLTAGE : DriveMode.CHASSIS_SPEEDS;
    NetworkTableInstance.getDefault().startServer();
    LOGGER.log(
        Level.INFO, "Connect AdvantageScope to localhost. Drive mode: {0}. Ctrl+C stops.", mode);

    try (Robot robot = new Robot(mode)) {
      long nextLoop = System.nanoTime();
      while (true) {
        robot.autonomousPeriodic();
        robot.simulationPeriodic();
        nextLoop += LOOP_NANOS;
        TimeUnit.NANOSECONDS.sleep(nextLoop - System.nanoTime());
      }
    }
  }
}
