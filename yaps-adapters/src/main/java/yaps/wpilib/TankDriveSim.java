// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;
import org.wpilib.units.measure.Voltage;
import yaps.core.runtime.SimRobot;
import yaps.core.runtime.SimWorld;
import yaps.spi.HardwareSimulationAdapter;

/**
 * Drives robot 0 of a {@link SimWorld} from the left and right motors of your tank drive code. The
 * robot needs a {@code TankRobotSimConfig}.
 *
 * <pre>{@code
 * TankDriveSim drive = new TankDriveSim(world, left, right);
 *
 * // Every 20 ms, in simulation only:
 * drive.simIterate(); // instead of world.simIterate()
 * world.updateTelemetry();
 * }</pre>
 *
 * <p>Your simulated encoders update once per {@link #simIterate()}. Pass the same motors to {@code
 * TankRobotSimConfig.withDriveAdapters(...)} as well to update them 250 times per second.
 */
public final class TankDriveSim {

  private final SimWorld world;
  private final SimRobot robot;

  /** Left, right. */
  private final List<HardwareSimulationAdapter> motors;

  /** Whether the world itself already sends the rotor state to the motors. */
  private final boolean updatedByWorld;

  private Consumer<Voltage> batteryVoltageConsumer = voltage -> {};

  /**
   * Connects the motors of both sides to robot 0. If a side has several motors, pass the leader.
   *
   * @param world world to drive in
   * @param left motor of the left side
   * @param right motor of the right side
   * @throws IllegalArgumentException if {@code TankRobotSimConfig.withDriveAdapters(...)} has other
   *     motors, or the same ones in another order
   */
  public TankDriveSim(
      final SimWorld world,
      final HardwareSimulationAdapter left,
      final HardwareSimulationAdapter right) {
    this.world = Objects.requireNonNull(world, "world must not be null");
    this.robot = world.getRobot(0);
    this.motors =
        List.of(
            Objects.requireNonNull(left, "left must not be null"),
            Objects.requireNonNull(right, "right must not be null"));
    List<HardwareSimulationAdapter> registered = robot.getDriveAdapters();
    this.updatedByWorld = registered.equals(motors);
    if (!registered.isEmpty() && !updatedByWorld) {
      throw new IllegalArgumentException(
          "TankRobotSimConfig.withDriveAdapters(...) has other motors. Use the same two in both,"
              + " in the same order: left, right.");
    }
  }

  /**
   * Sends the battery voltage to your code after every {@link #simIterate()}.
   *
   * @param consumer receives the battery voltage
   * @return this drive
   */
  public TankDriveSim withBatteryVoltageConsumer(final Consumer<Voltage> consumer) {
    this.batteryVoltageConsumer = Objects.requireNonNull(consumer, "consumer must not be null");
    return this;
  }

  /**
   * Reads the motor voltages, advances the world by 20 ms, and sends the rotor state back to the
   * motors.
   *
   * <p>This calls {@link SimWorld#simIterate()}, so do not call that one as well.
   */
  public void simIterate() {
    robot.setTankVoltages(readVoltage(0), readVoltage(1));
    world.simIterate();

    Voltage batteryVoltage = world.getBatteryVoltage();
    if (!updatedByWorld) {
      double time = world.getSimulationTime().in(Seconds);
      for (int side = 0; side < motors.size(); side++) {
        motors
            .get(side)
            .publishPhysicsState(
                robot.getDriveRotorPosition(side).in(Radians),
                robot.getDriveRotorVelocity(side).in(RadiansPerSecond),
                batteryVoltage.in(Volts),
                robot.getDriveStatorCurrent(side).in(Amps),
                time);
      }
    }
    batteryVoltageConsumer.accept(batteryVoltage);
  }

  private Voltage readVoltage(final int side) {
    double volts = motors.get(side).readCommandedOutput(world.getSimulationTime().in(Seconds));
    return Volts.of(Double.isFinite(volts) ? volts : 0.0);
  }
}
