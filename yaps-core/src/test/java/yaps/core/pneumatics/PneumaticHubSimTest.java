// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.pneumatics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static yaps.core.pneumatics.PneumaticTankDroopModel.ATMOSPHERE_PASCALS;
import static yaps.core.pneumatics.PneumaticTankDroopModel.PASCALS_PER_PSI;

import java.util.Collections;
import java.util.List;
import org.junit.jupiter.api.Test;
import yaps.core.pneumatics.PneumaticHubSim.ValveState;

final class PneumaticHubSimTest {

  private static final double DT = 0.001;
  private static final double VALVE_SECONDS = 0.01;
  private static final double REGULATOR = 60.0 * PASCALS_PER_PSI;
  private static final double BORE = 0.0381;
  private static final double ROD = 0.0111;
  private static final double STROKE = 0.10;
  private static final double DEAD_VOLUME = 1.0e-5;
  private static final double CAP_AREA = Math.PI * BORE * BORE / 4.0;
  private static final double ROD_END_AREA = CAP_AREA - Math.PI * ROD * ROD / 4.0;
  private static final DoubleActingCylinder CYLINDER =
      new DoubleActingCylinder(BORE, ROD, STROKE, DEAD_VOLUME);

  private static PneumaticHubSim hub(final PneumaticTankDroopModel tank) {
    return new PneumaticHubSim(tank, REGULATOR, VALVE_SECONDS, List.of(CYLINDER));
  }

  /** Moves the rod over the whole stroke in 0.2 s and waits 0.3 s. The tank must never gain air. */
  private static void stroke(
      final PneumaticHubSim hub, final PneumaticTankDroopModel tank, final ValveState valve) {
    hub.setValve(0, valve);
    for (int i = 1; i <= 500; i++) {
      double travel = STROKE * Math.min(1.0, i / 200.0);
      hub.setRodPosition(0, valve == ValveState.EXTEND ? travel : STROKE - travel);
      double before = tank.absolutePascals();
      hub.step(DT);
      assertTrue(tank.absolutePascals() <= before, "The tank gained pressure");
    }
  }

  @Test
  void clippardTankHoldsThirtyFiveCubicInches() {
    PneumaticTankDroopModel tank = PneumaticTankDroopModel.ofClippardTanks(2);
    assertEquals(5.7355e-4, PneumaticTankDroopModel.CLIPPARD_TANK_CUBIC_METERS, 1e-8);
    assertEquals(2.0 * 5.7355e-4, tank.volumeCubicMeters(), 2e-8);
    assertEquals(120.0 * PASCALS_PER_PSI, tank.gaugePascals(), 1e-6);
  }

  @Test
  void rodMakesPullingWeakerThanPushing() {
    PneumaticHubSim hub = hub(PneumaticTankDroopModel.ofClippardTanks(4));
    hub.setValve(0, ValveState.EXTEND);
    for (int i = 0; i < 500; i++) {
      hub.step(DT);
    }
    double push = hub.forceNewtons(0);
    assertEquals(REGULATOR * CAP_AREA, push, 1e-6);
    hub.setValve(0, ValveState.RETRACT);
    for (int i = 0; i < 500; i++) {
      hub.step(DT);
    }
    double pull = hub.forceNewtons(0);
    assertEquals(-REGULATOR * ROD_END_AREA, pull, 1e-6);
    assertTrue(-pull < push);
  }

  @Test
  void oneStrokeUsesTheAirThatFillsTheCapEnd() {
    PneumaticTankDroopModel tank = PneumaticTankDroopModel.ofClippardTanks(1);
    double before = tank.absolutePascals();
    PneumaticHubSim hub = hub(tank);
    hub.step(DT); // The rod starts at 0.
    stroke(hub, tank, ValveState.EXTEND);
    double filled = (REGULATOR + ATMOSPHERE_PASCALS) * (DEAD_VOLUME + CAP_AREA * STROKE);
    double alreadyThere = ATMOSPHERE_PASCALS * DEAD_VOLUME;
    double expected = (filled - alreadyThere) / tank.volumeCubicMeters();
    assertEquals(expected, before - tank.absolutePascals(), 1e-6 * expected);
  }

  @Test
  void tankPressureDropsWithEveryStrokeAndTakesTheForceWithIt() {
    PneumaticTankDroopModel tank = PneumaticTankDroopModel.ofClippardTanks(1);
    PneumaticHubSim hub = hub(tank);
    double previousTank = tank.absolutePascals();
    double previousPush = Double.POSITIVE_INFINITY;
    boolean belowRegulator = false;
    for (int cycle = 0; cycle < 4; cycle++) {
      stroke(hub, tank, ValveState.EXTEND);
      double push = hub.forceNewtons(0);
      assertTrue(tank.absolutePascals() < previousTank, "No droop in extension " + cycle);
      assertEquals(Math.min(REGULATOR, tank.gaugePascals()) * CAP_AREA, push, 1e-3);
      if (tank.gaugePascals() < REGULATOR) {
        assertTrue(push < previousPush, "The force did not drop in extension " + cycle);
        belowRegulator = true;
      }
      previousPush = push;
      previousTank = tank.absolutePascals();

      stroke(hub, tank, ValveState.RETRACT);
      assertTrue(tank.absolutePascals() < previousTank, "No droop in retraction " + cycle);
      assertTrue(tank.gaugePascals() > 0.0, "The tank ran empty");
      previousTank = tank.absolutePascals();
    }
    assertTrue(belowRegulator, "The test never emptied the tank below the regulator setting");
  }

  @Test
  void cylindersShareTheTank() {
    PneumaticTankDroopModel oneTank = PneumaticTankDroopModel.ofClippardTanks(1);
    PneumaticTankDroopModel sharedTank = PneumaticTankDroopModel.ofClippardTanks(1);
    PneumaticHubSim one = hub(oneTank);
    PneumaticHubSim two =
        new PneumaticHubSim(sharedTank, REGULATOR, VALVE_SECONDS, List.of(CYLINDER, CYLINDER));
    one.setValve(0, ValveState.EXTEND);
    two.setValve(0, ValveState.EXTEND);
    two.setValve(1, ValveState.EXTEND);
    for (int i = 0; i < 500; i++) {
      one.step(DT);
      two.step(DT);
    }
    double full = 120.0 * PASCALS_PER_PSI;
    assertEquals(
        2.0 * (full - oneTank.gaugePascals()), full - sharedTank.gaugePascals(), 1e-6 * full);
  }

  @Test
  void resetClearsTheActuatorsAndRepeatsTheRunExactly() {
    PneumaticTankDroopModel tank = PneumaticTankDroopModel.ofClippardTanks(1);
    PneumaticHubSim hub = hub(tank);
    stroke(hub, tank, ValveState.EXTEND);
    double firstPush = hub.forceNewtons(0);
    double firstTank = tank.absolutePascals();
    assertTrue(firstPush > 0.0);

    hub.reset();
    assertEquals(ValveState.VENTED, hub.valve(0));
    assertEquals(0.0, hub.capGaugePascals(0));
    assertEquals(0.0, hub.rodEndGaugePascals(0));
    assertEquals(0.0, hub.forceNewtons(0));
    assertEquals(120.0 * PASCALS_PER_PSI, tank.gaugePascals(), 1e-6);
    hub.step(DT);
    assertEquals(0.0, hub.forceNewtons(0), 1e-9, "Force came back after the reset");

    hub.reset();
    stroke(hub, tank, ValveState.EXTEND);
    assertEquals(firstPush, hub.forceNewtons(0));
    assertEquals(firstTank, tank.absolutePascals());
  }

  @Test
  void firstRodPositionIsNotAMove() {
    PneumaticHubSim hub = hub(PneumaticTankDroopModel.ofClippardTanks(1));
    hub.setRodPosition(0, STROKE);
    hub.step(DT);
    assertEquals(0.0, hub.forceNewtons(0), 1e-9);
  }

  @Test
  void emptyTankStaysAtAtmosphere() {
    PneumaticTankDroopModel tank = new PneumaticTankDroopModel(1e-4, 1000.0);
    assertEquals(0.1, tank.draw(5.0), 1e-9);
    assertEquals(0.0, tank.gaugePascals(), 1e-9);
    assertEquals(0.0, tank.draw(5.0), 1e-9);
  }

  @Test
  void rejectsImpossibleValues() {
    PneumaticTankDroopModel tank = PneumaticTankDroopModel.ofClippardTanks(1);
    PneumaticHubSim hub = hub(tank);
    assertThrows(
        IllegalArgumentException.class, () -> new DoubleActingCylinder(0.02, 0.02, 0.1, 1e-6));
    assertThrows(
        IllegalArgumentException.class, () -> new DoubleActingCylinder(0.02, 0.01, 0.1, 0.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> new PneumaticTankDroopModel(1e-3, 121.0 * PASCALS_PER_PSI));
    assertThrows(IllegalArgumentException.class, () -> PneumaticTankDroopModel.ofClippardTanks(0));
    assertThrows(IllegalArgumentException.class, () -> tank.draw(-1.0));
    assertThrows(IllegalArgumentException.class, () -> hub.step(0.0));
    assertThrows(IllegalArgumentException.class, () -> hub.setRodPosition(0, Double.NaN));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new PneumaticHubSim(tank, REGULATOR, VALVE_SECONDS, Collections.nCopies(9, CYLINDER)));
  }
}
