// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.aerodynamics;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Unit and trajectory verification tests for 3D projectile aerodynamics. */
final class ProjectileAerodynamicsTest {

  @Test
  void morrisonDragCapturesLaminarSubcriticalAndDragCrisisRegimes() {
    double cdLaminar = MorrisonDragModel.sphereDragCoefficient(100.0);
    double cdSubcritical = MorrisonDragModel.sphereDragCoefficient(5.0e4);
    double cdSupercritical = MorrisonDragModel.sphereDragCoefficient(4.0e5);

    assertTrue(cdLaminar > 0.9 && cdLaminar < 1.3);
    assertTrue(cdSubcritical > 0.38 && cdSubcritical < 0.48);
    assertTrue(cdSupercritical < 0.25);
    assertTrue(cdSupercritical < cdSubcritical);
  }

  @Test
  void backspinProducesUpwardMagnusLiftAndExtendsFlightRange() {
    ProjectileAerodynamicsModel model =
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FOAM_SPHERE);

    AerodynamicVector launchVel = new AerodynamicVector(14.0, 0.0, 9.0);
    AerodynamicForceResult backspinForces =
        model.evaluate(launchVel, new AerodynamicVector(0.0, -80.0, 0.0));
    AerodynamicForceResult topspinForces =
        model.evaluate(launchVel, new AerodynamicVector(0.0, 80.0, 0.0));

    assertTrue(backspinForces.magnusForceNewtons().z() > 0.0);
    assertTrue(topspinForces.magnusForceNewtons().z() < 0.0);
    assertTrue(backspinForces.buoyancyForceZNewtons() > 0.0);
    assertTrue(backspinForces.spinDecayTorqueNewtonMeters().y() > 0.0);

    double rangeBackspin = simulateRangeMeters(model, launchVel, -80.0, 0.002);
    double rangeNoSpin = simulateRangeMeters(model, launchVel, 0.0, 0.002);
    double rangeTopspin = simulateRangeMeters(model, launchVel, 80.0, 0.002);

    assertTrue(rangeBackspin > rangeNoSpin + 0.5);
    assertTrue(rangeNoSpin > rangeTopspin + 0.5);
  }

  @Test
  void fuelSphereIsASolidBallWithTheFuelSimDragCoefficient() {
    ProjectileAerodynamicsPreset fuel = ProjectileAerodynamicsPreset.FUEL_SPHERE;
    assertEquals(0.2155, fuel.massKilograms(), 0.0);
    assertEquals(0.075, fuel.radiusMeters(), 0.0);
    double solidSphere = 0.4 * fuel.massKilograms() * fuel.radiusMeters() * fuel.radiusMeters();
    assertEquals(solidSphere, fuel.momentOfInertiaKgMetersSquared(), 1e-9);
    AerodynamicForceResult forces =
        new ProjectileAerodynamicsModel(fuel)
            .evaluate(new AerodynamicVector(10.0, 0.0, 0.0), AerodynamicVector.ZERO);
    // Quadratic drag with Cd = 0.47 on a 0.150 m sphere at 10 m/s.
    double expected = 0.5 * 1.225 * 0.47 * Math.PI * 0.075 * 0.075 * 100.0;
    assertEquals(-expected, forces.dragForceNewtons().x(), 0.01 * expected);
  }

  @Test
  void rk4TrajectoryConvergesUnderStepSizeHalving() {
    ProjectileAerodynamicsModel model =
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.LIGHTWEIGHT_HOLLOW_SPHERE);
    AerodynamicVector launchVel = new AerodynamicVector(12.0, 0.0, 8.0);

    double rangeCoarse = simulateRangeMeters(model, launchVel, -60.0, 0.004);
    double rangeFine = simulateRangeMeters(model, launchVel, -60.0, 0.001);

    assertTrue(Math.abs(rangeCoarse - rangeFine) < 0.02);
    assertTrue(model.preset().addedMassKilograms() > 0.0);
  }

  private static double simulateRangeMeters(
      final ProjectileAerodynamicsModel model,
      final AerodynamicVector launchVelocity,
      final double spinYRadPerSec,
      final double dtSeconds) {
    ProjectileAerodynamicsModel.ProjectileFlightState state =
        new ProjectileAerodynamicsModel.ProjectileFlightState(
            new AerodynamicVector(0.0, 0.0, 1.0),
            launchVelocity,
            new AerodynamicVector(0.0, spinYRadPerSec, 0.0));

    for (int step = 0; step < 5000; step++) {
      ProjectileAerodynamicsModel.ProjectileFlightState next = model.stepRk4(state, dtSeconds);
      if (next.positionMeters().z() <= 0.0) {
        double frac =
            state.positionMeters().z() / (state.positionMeters().z() - next.positionMeters().z());
        return state.positionMeters().x()
            + frac * (next.positionMeters().x() - state.positionMeters().x());
      }
      state = next;
    }
    return state.positionMeters().x();
  }
}
