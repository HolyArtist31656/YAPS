// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import java.util.Objects;
import java.util.concurrent.locks.LockSupport;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import yaps.core.config.RobotSimConfig;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;

/**
 * Runs a world in real time, for simulated motor controllers whose firmware does so too.
 *
 * <p>Without this, {@code simIterate()} computes its twenty 1 ms steps at once and then waits for
 * the next loop. Firmware that runs its closed loop on its own clock, as that of Phoenix 6 does,
 * would then see the mechanism jump every 20 ms.
 */
public final class MechanismSim {

  private MechanismSim() {}

  /**
   * Creates the world on its own thread and runs it with the 1 ms steps spread evenly over time.
   *
   * @param config config of the world; do not change it before the world is created
   * @param loop runs every 20 ms on that thread and must step the world once, for example {@code w
   *     -> { w.simIterate(); w.updateTelemetry(); }}
   * @return the running thread; interrupt it to stop and close the world
   */
  public static Thread startRealTime(final SimWorldConfig config, final Consumer<SimWorld> loop) {
    Objects.requireNonNull(config);
    Objects.requireNonNull(loop);
    Thread thread =
        new Thread(
            () -> {
              try (SimWorld world = createPacedWorld(config)) {
                while (!Thread.currentThread().isInterrupted()) {
                  loop.accept(world);
                }
              }
            },
            "YAPS mechanisms");
    thread.setDaemon(true);
    thread.start();
    return thread;
  }

  /** The world keeps the listener it was created with, so the config can get its own one back. */
  private static SimWorld createPacedWorld(final SimWorldConfig config) {
    RobotSimConfig robot = config.getRobotConfig();
    DoubleConsumer userListener = robot.getStepListener().orElse(time -> {});
    robot.withStepListener(userListener.andThen(new RealTimePacer()));
    try {
      return new SimWorld(config);
    } finally {
      robot.withStepListener(userListener);
    }
  }

  /** Waits after each step until the clock has caught up with the simulated time. */
  private static final class RealTimePacer implements DoubleConsumer {
    /** Later than this, it gives up on catching up, for example after a breakpoint. */
    private static final long MAX_LAG_NANOS = 100_000_000L;

    private long offsetNanos;
    private boolean started;

    @Override
    public void accept(final double timeSeconds) {
      long simNanos = (long) (timeSeconds * 1e9);
      long now = System.nanoTime();
      if (!started || now - (offsetNanos + simNanos) > MAX_LAG_NANOS) {
        started = true;
        offsetNanos = now - simNanos;
      }
      long due = offsetNanos + simNanos;
      while (due - System.nanoTime() > 0 && !Thread.currentThread().isInterrupted()) {
        LockSupport.parkNanos(due - System.nanoTime());
      }
    }
  }
}
