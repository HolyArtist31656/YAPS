// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Volts;

import java.util.List;
import java.util.Objects;
import java.util.concurrent.locks.LockSupport;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.jspecify.annotations.Nullable;
import yaps.core.config.RobotSimConfig;
import yaps.core.runtime.SimWorld;
import yaps.spi.HardwareSimulationAdapter;

/**
 * Runs the mechanism motors of a custom YAPS robot every 1 ms.
 *
 * <p>YAPS reads the drive motors on every physics step, and this class wraps one of them to step
 * the mechanisms too. So call {@code configure(...)} instead of {@code withDriveAdapters(...)}.
 *
 * <pre>{@code
 * MechanismSim mechanisms = new MechanismSim(elevator, arm);
 * SimWorld world = new SimWorld(new SimWorldConfig(mechanisms.configure(robotConfig)));
 * mechanisms.attach(world);
 * }</pre>
 */
public final class MechanismSim {
  private static final HardwareSimulationAdapter NOT_CONNECTED = new ObservingAdapter();

  /** Later than this, the thread gives up on catching up, for example after a breakpoint. */
  private static final long MAX_LAG_NANOS = 100_000_000L;

  private final List<MechanismMotor> motors;
  private @Nullable SimWorld world;
  private double lastStepSeconds = Double.NEGATIVE_INFINITY;

  private volatile boolean realTime;
  private long realTimeOffsetNanos;
  private boolean realTimeStarted;

  /**
   * Creates the simulation of these motors.
   *
   * @param motors every mechanism motor of the robot
   */
  public MechanismSim(final MechanismMotor... motors) {
    this.motors = List.of(motors);
  }

  /**
   * Prepares a robot whose drive is not run from motor voltages.
   *
   * @param config config of the robot, with your MJCF
   * @return the same config
   */
  public RobotSimConfig configure(final RobotSimConfig config) {
    return configure(config, NOT_CONNECTED, NOT_CONNECTED, NOT_CONNECTED, NOT_CONNECTED);
  }

  /**
   * Prepares a robot with simulated drive motors. Replaces {@code withDriveAdapters(...)}.
   *
   * <p>If you also use {@code SwerveDriveSim}, build it from {@code
   * world.getRobot(0).getDriveAdapters()}, not from these four.
   *
   * @param config config of the robot, with your MJCF
   * @param frontLeft front left drive motor
   * @param frontRight front right drive motor
   * @param backLeft back left drive motor
   * @param backRight back right drive motor
   * @return the same config
   */
  public RobotSimConfig configure(
      final RobotSimConfig config,
      final HardwareSimulationAdapter frontLeft,
      final HardwareSimulationAdapter frontRight,
      final HardwareSimulationAdapter backLeft,
      final HardwareSimulationAdapter backRight) {
    return config.withDriveAdapters(
        new SteppingAdapter(frontLeft), frontRight, backLeft, backRight);
  }

  /**
   * Connects the motors to the world. Call it once, on the thread that created the world.
   *
   * @param world world made from the config of {@code configure(...)}
   * @throws IllegalArgumentException if the MJCF has no such joint or actuator
   * @throws IllegalStateException if the world was not made from the config of {@code
   *     configure(...)}
   */
  public void attach(final SimWorld world) {
    Objects.requireNonNull(world);
    boolean configured =
        world.getRobot(0).getDriveAdapters().stream()
            .anyMatch(a -> a instanceof SteppingAdapter s && s.owner() == this);
    if (!configured) {
      throw new IllegalStateException(
          "Pass the RobotSimConfig through MechanismSim.configure(...) before creating"
              + " the SimWorld");
    }
    this.world = world;
    lastStepSeconds = Double.NEGATIVE_INFINITY;
    stepMotors(0.0);
  }

  /**
   * Creates the world on its own thread and runs it in real time, with the 1 ms steps spread out
   * evenly. Use this when a vendor's simulated firmware runs its own closed loop in real time, as
   * Phoenix 6 does. Do not call {@link #attach}.
   *
   * @param createWorld creates the world from the config of {@code configure(...)}
   * @param loop runs every 20 ms on that thread and must step the world once, for example {@code w
   *     -> { w.simIterate(); w.updateTelemetry(); }}
   * @return the running thread; interrupt it to stop and close the world
   */
  public Thread startRealTime(final Supplier<SimWorld> createWorld, final Consumer<SimWorld> loop) {
    Objects.requireNonNull(createWorld);
    Objects.requireNonNull(loop);
    Thread thread =
        new Thread(
            () -> {
              try (SimWorld created = createWorld.get()) {
                attach(created);
                realTimeStarted = false;
                realTime = true;
                while (!Thread.currentThread().isInterrupted()) {
                  loop.accept(created);
                }
              } finally {
                realTime = false;
              }
            },
            "YAPS mechanisms");
    thread.setDaemon(true);
    thread.start();
    return thread;
  }

  private void stepMotors(final double timeSeconds) {
    // SwerveDriveSim reads the drive motors once more per loop, at a time already stepped.
    SimWorld current = world;
    if (current == null || timeSeconds <= lastStepSeconds + 1e-6) {
      return;
    }
    lastStepSeconds = timeSeconds;
    double busVolts = current.getBatteryVoltage().in(Volts);
    for (MechanismMotor motor : motors) {
      motor.step(current.getRobot(0), busVolts, timeSeconds);
    }
    if (realTime) {
      waitUntil(timeSeconds);
    }
  }

  private void waitUntil(final double timeSeconds) {
    long simNanos = (long) (timeSeconds * 1e9);
    long now = System.nanoTime();
    if (!realTimeStarted || now - (realTimeOffsetNanos + simNanos) > MAX_LAG_NANOS) {
      realTimeStarted = true;
      realTimeOffsetNanos = now - simNanos;
    }
    long due = realTimeOffsetNanos + simNanos;
    while (due - System.nanoTime() > 0 && !Thread.currentThread().isInterrupted()) {
      LockSupport.parkNanos(due - System.nanoTime());
    }
  }

  /** Passes a drive motor through unchanged and steps the mechanisms when YAPS reads it. */
  private final class SteppingAdapter implements HardwareSimulationAdapter {
    private final HardwareSimulationAdapter driveMotor;

    SteppingAdapter(final HardwareSimulationAdapter driveMotor) {
      this.driveMotor = Objects.requireNonNull(driveMotor);
    }

    MechanismSim owner() {
      return MechanismSim.this;
    }

    @Override
    public String adapterName() {
      return driveMotor.adapterName();
    }

    @Override
    public double readCommandedOutput(final double timeSeconds) {
      stepMotors(timeSeconds);
      return driveMotor.readCommandedOutput(timeSeconds);
    }

    @Override
    public void publishPhysicsState(
        final double positionRad,
        final double velocityRadPerSec,
        final double busVolts,
        final double timeSeconds) {
      driveMotor.publishPhysicsState(positionRad, velocityRadPerSec, busVolts, timeSeconds);
    }

    @Override
    public void publishPhysicsState(
        final double positionRad,
        final double velocityRadPerSec,
        final double busVolts,
        final double statorAmps,
        final double timeSeconds) {
      driveMotor.publishPhysicsState(
          positionRad, velocityRadPerSec, busVolts, statorAmps, timeSeconds);
    }
  }

  /** Always 0, which YAPS treats as "does not drive". */
  private static final class ObservingAdapter implements HardwareSimulationAdapter {
    @Override
    public String adapterName() {
      return "not connected";
    }

    @Override
    public double readCommandedOutput(final double timeSeconds) {
      return 0.0;
    }

    @Override
    public void publishPhysicsState(
        final double positionRad,
        final double velocityRadPerSec,
        final double busVolts,
        final double timeSeconds) {}
  }
}
