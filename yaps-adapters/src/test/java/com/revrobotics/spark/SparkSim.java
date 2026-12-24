// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package com.revrobotics.spark;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.sim.REVSim;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

/** Stand-in with the names and signatures of REVLib 2027.0.0-beta-1. See {@link REVSim}. */
public class SparkSim {

  /** How the CAN bus is simulated. */
  public enum BusFidelity {
    kInstant,
    kRealistic
  }

  /** Voltage that {@link #iterate} returns. */
  public double appliedVolts;

  /** Calls that reached this motor, in order. */
  public final List<String> calls = new ArrayList<>();

  public double positionRotations;
  public double velocityRadPerSec;
  public double busVolts = Double.NaN;

  /** Records the bus model. */
  public static void setBusFidelity(final BusFidelity fidelity) {
    REVSim.CALLS.add("fidelity " + fidelity);
  }

  /** Records the state of the rotor and returns {@link #appliedVolts}. */
  public Voltage iterate(final AngularVelocity motorVelocity, final Angle motorPosition) {
    calls.add("iterate");
    velocityRadPerSec = motorVelocity.in(RadiansPerSecond);
    positionRotations = motorPosition.in(Rotations);
    return Volts.of(appliedVolts);
  }

  /** Records the battery voltage. */
  public void setBusVoltage(final double volts) {
    calls.add("setBusVoltage");
    busVolts = volts;
  }

  /** Records whether the motor heats up. */
  public void setTemperatureSimEnabled(final boolean enabled) {
    calls.add("temperature " + enabled);
  }
}
