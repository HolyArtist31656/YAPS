// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.bus;

import java.util.Objects;
import java.util.function.DoubleConsumer;

/**
 * Deterministic multi-rate FRC simulation scheduler coordinating 1000 Hz physics/ESC substeps, 250
 * Hz odometry status-frame publishing, and 50 Hz WPILib robot-loop callbacks with zero wall-clock
 * dependencies.
 */
public final class SubstepSimulationScheduler {

  private static final int DEFAULT_SUBSTEPS_PER_ODOMETRY_TICK = 4;
  private static final int DEFAULT_SUBSTEPS_PER_ROBOT_TICK = 20;
  private static final double DEFAULT_SUBSTEP_SECONDS = 0.001;

  private final double substepSeconds;
  private final int substepsPerOdometryTick;
  private final int substepsPerRobotTick;

  private long totalSubsteps;
  private long totalOdometryTicks;
  private long totalRobotTicks;

  /** Creates a standard FRC 1000 Hz / 250 Hz / 50 Hz deterministic scheduler. */
  public SubstepSimulationScheduler() {
    this(
        DEFAULT_SUBSTEP_SECONDS,
        DEFAULT_SUBSTEPS_PER_ODOMETRY_TICK,
        DEFAULT_SUBSTEPS_PER_ROBOT_TICK);
  }

  /**
   * Creates a custom multi-rate deterministic scheduler.
   *
   * @param substepSeconds fixed inner physics/ESC substep interval in seconds
   * @param substepsPerOdometryTick number of inner substeps per odometry publish
   * @param substepsPerRobotTick number of inner substeps per robot periodic tick
   */
  public SubstepSimulationScheduler(
      final double substepSeconds,
      final int substepsPerOdometryTick,
      final int substepsPerRobotTick) {
    if (!Double.isFinite(substepSeconds) || substepSeconds <= 0.0) {
      throw new IllegalArgumentException("substepSeconds must be finite and positive");
    }
    if (substepsPerOdometryTick <= 0 || substepsPerRobotTick <= 0) {
      throw new IllegalArgumentException("substep cadence counts must be positive");
    }
    this.substepSeconds = substepSeconds;
    this.substepsPerOdometryTick = substepsPerOdometryTick;
    this.substepsPerRobotTick = substepsPerRobotTick;
  }

  /**
   * Advances exactly one robot periodic cycle (20 ms by default), invoking inner physics/ESC,
   * odometry, and robot-loop callbacks at exact deterministic timestamps.
   *
   * @param onPhysicsSubstep callback invoked at 1 kHz with current simulated time (s)
   * @param onOdometryPublish callback invoked at 250 Hz with current simulated time (s)
   * @param onRobotPeriodic callback invoked at 50 Hz with current simulated time (s)
   */
  public void stepRobotPeriod(
      final DoubleConsumer onPhysicsSubstep,
      final DoubleConsumer onOdometryPublish,
      final DoubleConsumer onRobotPeriodic) {
    Objects.requireNonNull(onPhysicsSubstep, "onPhysicsSubstep");
    Objects.requireNonNull(onOdometryPublish, "onOdometryPublish");
    Objects.requireNonNull(onRobotPeriodic, "onRobotPeriodic");

    for (int i = 0; i < substepsPerRobotTick; i++) {
      totalSubsteps++;
      final double simTimeSeconds = totalSubsteps * substepSeconds;
      onPhysicsSubstep.accept(simTimeSeconds);
      if (totalSubsteps % substepsPerOdometryTick == 0L) {
        totalOdometryTicks++;
        onOdometryPublish.accept(simTimeSeconds);
      }
    }
    totalRobotTicks++;
    onRobotPeriodic.accept(totalSubsteps * substepSeconds);
  }

  /**
   * Returns total executed inner 1 kHz physics/ESC substeps.
   *
   * @return total substeps
   */
  public long totalSubsteps() {
    return totalSubsteps;
  }

  /**
   * Returns total executed 250 Hz odometry publish ticks.
   *
   * @return total odometry ticks
   */
  public long totalOdometryTicks() {
    return totalOdometryTicks;
  }

  /**
   * Returns total executed 50 Hz robot periodic ticks.
   *
   * @return total robot ticks
   */
  public long totalRobotTicks() {
    return totalRobotTicks;
  }

  /**
   * Returns cumulative simulated time in seconds.
   *
   * @return simulated time in seconds
   */
  public double simulatedTimeSeconds() {
    return totalSubsteps * substepSeconds;
  }
}
