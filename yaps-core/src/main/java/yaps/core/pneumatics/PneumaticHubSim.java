// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.pneumatics;

import java.util.List;
import java.util.Objects;

/**
 * A pneumatic hub with double solenoid valves and cylinders that share the same tanks.
 *
 * <p>In each physics step, give the hub the rod positions, call {@link #step}, and apply {@link
 * #forceNewtons} to the rods. The regulator passes on the lower of its setting and the tank
 * pressure, so the cylinders get weaker once the tanks fall below the setting.
 *
 * <p>The air flows through a valve with a fixed time constant. There is no compressor.
 */
public final class PneumaticHubSim {

  /** Double solenoids on one hub: a REV Pneumatic Hub has 16 channels, and each valve needs 2. */
  public static final int MAX_CYLINDERS = 8;

  /** What a valve connects to the tanks. The other side of the cylinder is open to the air. */
  public enum ValveState {
    /** Both sides are open to the air. Every valve starts like this. */
    VENTED,
    /** Air pushes the rod out. */
    EXTEND,
    /** Air pulls the rod in. */
    RETRACT
  }

  /** The air on one side of a piston. */
  private static final class Chamber {
    double absolutePascals = PneumaticTankDroopModel.ATMOSPHERE_PASCALS;
    double volumeCubicMeters;

    double gaugePascals() {
      return absolutePascals - PneumaticTankDroopModel.ATMOSPHERE_PASCALS;
    }
  }

  private static final class Actuator {
    final DoubleActingCylinder cylinder;
    final Chamber cap = new Chamber();
    final Chamber rodEnd = new Chamber();
    ValveState valve = ValveState.VENTED;
    double positionMeters;
    boolean stepped;

    Actuator(final DoubleActingCylinder cylinder) {
      this.cylinder = cylinder;
    }

    void reset() {
      cap.absolutePascals = PneumaticTankDroopModel.ATMOSPHERE_PASCALS;
      rodEnd.absolutePascals = PneumaticTankDroopModel.ATMOSPHERE_PASCALS;
      valve = ValveState.VENTED;
      positionMeters = 0.0;
      stepped = false;
    }
  }

  private final PneumaticTankDroopModel tank;
  private final double regulatorAbsolutePascals;
  private final double valveTimeConstantSeconds;
  private final List<Actuator> actuators;

  /**
   * Connects cylinders to the tanks. Their index in the list is their index in this class.
   *
   * @param tank tanks that only this hub uses, because {@link #reset()} fills them
   * @param regulatorGaugePascals setting of the regulator above the atmosphere in Pa
   * @param valveTimeConstantSeconds time in which a side gets 63% closer to its final pressure, in
   *     seconds
   * @param cylinders 1 to 8 cylinders
   */
  public PneumaticHubSim(
      final PneumaticTankDroopModel tank,
      final double regulatorGaugePascals,
      final double valveTimeConstantSeconds,
      final List<DoubleActingCylinder> cylinders) {
    this.tank = Objects.requireNonNull(tank, "tank");
    requirePositive(regulatorGaugePascals, "regulatorGaugePascals");
    requirePositive(valveTimeConstantSeconds, "valveTimeConstantSeconds");
    if (cylinders.isEmpty() || cylinders.size() > MAX_CYLINDERS) {
      throw new IllegalArgumentException("A hub needs 1 to " + MAX_CYLINDERS + " cylinders");
    }
    this.regulatorAbsolutePascals =
        regulatorGaugePascals + PneumaticTankDroopModel.ATMOSPHERE_PASCALS;
    this.valveTimeConstantSeconds = valveTimeConstantSeconds;
    this.actuators = cylinders.stream().map(Actuator::new).toList();
  }

  /**
   * Switches a valve. Takes effect at the next step.
   *
   * @param index index of the cylinder
   * @param state new state of the valve
   */
  public void setValve(final int index, final ValveState state) {
    actuators.get(index).valve = Objects.requireNonNull(state, "state");
  }

  /**
   * Tells the hub where a rod is. Positions outside of the stroke count as the nearest end.
   *
   * @param index index of the cylinder
   * @param positionMeters how far the rod is out in meters
   */
  public void setRodPosition(final int index, final double positionMeters) {
    if (!Double.isFinite(positionMeters)) {
      throw new IllegalArgumentException("positionMeters must be finite");
    }
    final Actuator actuator = actuators.get(index);
    actuator.positionMeters = Math.clamp(positionMeters, 0.0, actuator.cylinder.strokeMeters());
  }

  /**
   * Moves the air for one physics step.
   *
   * @param dtSeconds length of the step in seconds
   */
  public void step(final double dtSeconds) {
    requirePositive(dtSeconds, "dtSeconds");
    final double blend = -StrictMath.expm1(-dtSeconds / valveTimeConstantSeconds);
    for (int i = 0; i < actuators.size(); i++) {
      final Actuator actuator = actuators.get(i);
      final double capVolume = actuator.cylinder.capVolumeCubicMeters(actuator.positionMeters);
      final double rodEndVolume =
          actuator.cylinder.rodEndVolumeCubicMeters(actuator.positionMeters);
      if (!actuator.stepped) {
        // The first position is where the rod starts, not a move from 0.
        actuator.cap.volumeCubicMeters = capVolume;
        actuator.rodEnd.volumeCubicMeters = rodEndVolume;
        actuator.stepped = true;
      }
      stepChamber(actuator.cap, actuator.valve == ValveState.EXTEND, capVolume, blend);
      stepChamber(actuator.rodEnd, actuator.valve == ValveState.RETRACT, rodEndVolume, blend);
    }
  }

  private void stepChamber(
      final Chamber chamber, final boolean supplied, final double newVolume, final double blend) {
    final double airJoules = chamber.absolutePascals * chamber.volumeCubicMeters;
    final double moved = airJoules / newVolume;
    chamber.volumeCubicMeters = newVolume;
    if (!supplied) {
      chamber.absolutePascals =
          moved + blend * (PneumaticTankDroopModel.ATMOSPHERE_PASCALS - moved);
      return;
    }
    // Below the regulator setting, the air flows until the tanks and the chamber are equal.
    final double tankVolume = tank.volumeCubicMeters();
    final double equalized =
        (tank.absolutePascals() * tankVolume + airJoules) / (tankVolume + newVolume);
    final double target = StrictMath.min(regulatorAbsolutePascals, equalized);
    if (target > moved) {
      final double drawn = tank.draw(blend * (target - moved) * newVolume);
      chamber.absolutePascals = (airJoules + drawn) / newVolume;
    } else {
      // The regulator lets out pressure above its setting. Nothing goes back into the tanks.
      chamber.absolutePascals = moved + blend * (target - moved);
    }
  }

  /** Fills the tanks, vents every cylinder, and sets all valves, rod positions and forces to 0. */
  public void reset() {
    tank.reset();
    actuators.forEach(Actuator::reset);
  }

  /**
   * Returns the state of a valve.
   *
   * @param index index of the cylinder
   * @return last state from {@link #setValve}, or {@link ValveState#VENTED}
   */
  public ValveState valve(final int index) {
    return actuators.get(index).valve;
  }

  /**
   * Returns the pressure on the cap end, which pushes the rod out.
   *
   * @param index index of the cylinder
   * @return pressure above the atmosphere in Pa
   */
  public double capGaugePascals(final int index) {
    return actuators.get(index).cap.gaugePascals();
  }

  /**
   * Returns the pressure on the rod end, which pulls the rod in.
   *
   * @param index index of the cylinder
   * @return pressure above the atmosphere in Pa
   */
  public double rodEndGaugePascals(final int index) {
    return actuators.get(index).rodEnd.gaugePascals();
  }

  /**
   * Returns the force of the air on a rod, without the friction of the seals.
   *
   * @param index index of the cylinder
   * @return force in N, positive when it pushes the rod out
   */
  public double forceNewtons(final int index) {
    return actuators
        .get(index)
        .cylinder
        .forceNewtons(capGaugePascals(index), rodEndGaugePascals(index));
  }

  private static void requirePositive(final double value, final String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and > 0");
    }
  }
}
