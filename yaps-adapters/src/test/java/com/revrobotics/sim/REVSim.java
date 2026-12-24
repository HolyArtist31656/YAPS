// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package com.revrobotics.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.wpilib.units.measure.Current;

/**
 * Stand-in with the names and signatures of REVLib 2027.0.0-beta-1. The build does not depend on
 * REVLib, which needs a newer WPILib than YAPS.
 */
public final class REVSim {

  /** Calls that reached REVLib's shared settings, in order. */
  public static final List<String> CALLS = new ArrayList<>();

  /** Loads that are not closed. */
  public static final List<Supplier<Current>> LOADS = new ArrayList<>();

  private REVSim() {}

  /** Records who writes the battery voltage of the robot controller. */
  public static void autoWriteRobotControllerVoltage(final boolean enabled) {
    CALLS.add("autoWrite " + enabled);
  }

  /** Returns the shared battery. */
  public static Battery battery() {
    return new Battery();
  }

  /** Returns the noise settings. */
  public static Noise noise() {
    return new Noise();
  }

  /** The shared battery. */
  public static final class Battery {
    /** Records a load. */
    public Load addLoad(final Supplier<Current> current) {
      LOADS.add(current);
      return new Load(current);
    }
  }

  /** A load on the battery. */
  public static final class Load implements AutoCloseable {
    private final Supplier<Current> current;

    Load(final Supplier<Current> current) {
      this.current = current;
    }

    @Override
    public void close() {
      LOADS.remove(current);
    }
  }

  /** Sensor noise. */
  public static final class Noise {
    /** Records the seed. */
    public void setSeed(final long seed) {
      CALLS.add("seed " + seed);
    }
  }
}
