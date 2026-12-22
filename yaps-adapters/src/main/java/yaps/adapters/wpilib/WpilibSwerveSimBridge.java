// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

/**
 * Single-call {@code simulationPeriodic()} bridge connecting four WPILib/vendor swerve drive
 * adapters, battery voltage simulation, and AdvantageScope pose telemetry to {@link YapsWorld}.
 *
 * <p>The bridge reads each adapter once per 20 ms and never sends rotor position or velocity back
 * to it. For rotor feedback, register the adapters with {@code
 * RobotSimulationConfig.Builder.withHardwareAdapter(...)} and call {@link
 * YapsWorld#stepRobotPeriod()} directly.
 */
public final class WpilibSwerveSimBridge implements AutoCloseable {

  private final YapsWorld world;
  private final WpilibMotorControllerAdapter frontLeft;
  private final WpilibMotorControllerAdapter frontRight;
  private final WpilibMotorControllerAdapter backLeft;
  private final WpilibMotorControllerAdapter backRight;
  private final DoubleConsumer busVoltageConsumer;
  private final Consumer<double[]> advantageScopePoseConsumer;

  /**
   * Creates a WPILib swerve simulation bridge around an initialized {@link YapsWorld}.
   *
   * @param world initialized YAPS simulation world
   * @param frontLeft front-left swerve drive adapter
   * @param frontRight front-right swerve drive adapter
   * @param backLeft back-left swerve drive adapter
   * @param backRight back-right swerve drive adapter
   * @param busVoltageConsumer callback updating simulated SystemCore bus voltage
   * @param advantageScopePoseConsumer callback publishing 7-element AdvantageScope pose arrays
   */
  public WpilibSwerveSimBridge(
      final YapsWorld world,
      final WpilibMotorControllerAdapter frontLeft,
      final WpilibMotorControllerAdapter frontRight,
      final WpilibMotorControllerAdapter backLeft,
      final WpilibMotorControllerAdapter backRight,
      final DoubleConsumer busVoltageConsumer,
      final Consumer<double[]> advantageScopePoseConsumer) {
    this.world = Objects.requireNonNull(world, "world must not be null");
    this.frontLeft = Objects.requireNonNull(frontLeft, "frontLeft must not be null");
    this.frontRight = Objects.requireNonNull(frontRight, "frontRight must not be null");
    this.backLeft = Objects.requireNonNull(backLeft, "backLeft must not be null");
    this.backRight = Objects.requireNonNull(backRight, "backRight must not be null");
    this.busVoltageConsumer =
        Objects.requireNonNull(busVoltageConsumer, "busVoltageConsumer must not be null");
    this.advantageScopePoseConsumer =
        Objects.requireNonNull(
            advantageScopePoseConsumer, "advantageScopePoseConsumer must not be null");
  }

  /**
   * Reads all four swerve drive commands, steps {@link YapsWorld} by one 20 ms WPILib robot period,
   * updates bus voltage, and publishes the AdvantageScope Center-origin pose array.
   *
   * @return resulting immutable world snapshot
   */
  public YapsWorldSnapshot update() {
    double now = 0.0;
    world.setDriveModuleVoltages(
        frontLeft.readCommandedOutput(now),
        frontRight.readCommandedOutput(now),
        backLeft.readCommandedOutput(now),
        backRight.readCommandedOutput(now));
    YapsWorldSnapshot snapshot = world.stepRobotPeriod();
    busVoltageConsumer.accept(snapshot.batteryVoltageVolts());
    advantageScopePoseConsumer.accept(snapshot.advantageScopeCenterPoseArray());
    return snapshot;
  }

  @Override
  public void close() {
    world.close();
  }
}
