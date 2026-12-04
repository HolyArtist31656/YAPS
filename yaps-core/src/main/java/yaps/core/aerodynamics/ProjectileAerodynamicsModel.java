// Copyright (c) 2026 YAPS Contributors.
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.aerodynamics;

import java.util.Objects;

/**
 * 3D projectile aerodynamics engine combining Morrison drag, saturating Nathan Magnus lift,
 * rotational spin decay, buoyancy, spherical added mass, and RK4 trajectory integration.
 */
public final class ProjectileAerodynamicsModel {

  /** Standard Earth gravitational acceleration in m/s^2. */
  public static final double STANDARD_GRAVITY_MPS2 = 9.80665;

  private static final double MIN_SPEED_EPSILON = 1.0e-9;

  private final ProjectileAerodynamicsPreset preset;
  private final double gravityMetersPerSecondSquared;

  /**
   * 3D translational and rotational flight state in NWU world coordinates.
   *
   * @param positionMeters center-of-mass position in meters
   * @param velocityMetersPerSecond linear velocity in meters per second
   * @param angularVelocityRadPerSec spin vector in radians per second
   */
  public record ProjectileFlightState(
      AerodynamicVector3 positionMeters,
      AerodynamicVector3 velocityMetersPerSecond,
      AerodynamicVector3 angularVelocityRadPerSec) {

    /** Validates that all state vectors are non-null. */
    public ProjectileFlightState {
      Objects.requireNonNull(positionMeters, "positionMeters must not be null");
      Objects.requireNonNull(velocityMetersPerSecond, "velocityMetersPerSecond must not be null");
      Objects.requireNonNull(
          angularVelocityRadPerSec, "angularVelocityRadPerSec must not be null");
    }
  }

  /**
   * Creates an aerodynamics model using standard Earth gravity.
   *
   * @param preset validated projectile aerodynamics preset
   */
  public ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset preset) {
    this(preset, STANDARD_GRAVITY_MPS2);
  }

  /**
   * Creates an aerodynamics model with a custom gravitational acceleration magnitude.
   *
   * @param preset validated projectile aerodynamics preset
   * @param gravityMetersPerSecondSquared local gravitational acceleration magnitude in m/s^2
   */
  public ProjectileAerodynamicsModel(
      ProjectileAerodynamicsPreset preset, double gravityMetersPerSecondSquared) {
    this.preset = Objects.requireNonNull(preset, "preset must not be null");
    if (!Double.isFinite(gravityMetersPerSecondSquared) || gravityMetersPerSecondSquared < 0.0) {
      throw new IllegalArgumentException(
          "gravityMetersPerSecondSquared must be finite and >= 0");
    }
    this.gravityMetersPerSecondSquared = gravityMetersPerSecondSquared;
  }

  /**
   * Returns the aerodynamic preset backing this model.
   *
   * @return projectile aerodynamics preset
   */
  public ProjectileAerodynamicsPreset preset() {
    return preset;
  }

  /**
   * Evaluates aerodynamic drag, Magnus lift, buoyancy, and spin-decay torque in still air.
   *
   * @param velocityMetersPerSecond projectile linear velocity in m/s
   * @param angularVelocityRadPerSec projectile angular velocity in rad/s
   * @return full 3D aerodynamic force and diagnostic result
   */
  public AerodynamicForceResult evaluate(
      AerodynamicVector3 velocityMetersPerSecond, AerodynamicVector3 angularVelocityRadPerSec) {
    Objects.requireNonNull(velocityMetersPerSecond, "velocityMetersPerSecond must not be null");
    Objects.requireNonNull(
        angularVelocityRadPerSec, "angularVelocityRadPerSec must not be null");

    double speed = velocityMetersPerSecond.magnitude();
    double omegaMag = angularVelocityRadPerSec.magnitude();
    double radius = preset.radiusMeters();
    double area = preset.crossSectionalAreaSquareMeters();
    double rho = preset.airDensityKgPerCubicMeter();
    double buoyancyZ = preset.buoyancyForceNewtons(gravityMetersPerSecondSquared);

    AerodynamicVector3 spinTorque =
        omegaMag > MIN_SPEED_EPSILON
            ? angularVelocityRadPerSec.scale(
                -preset.spinDecayCoefficient() * rho * area * radius * radius * radius * omegaMag)
            : AerodynamicVector3.ZERO;

    if (speed <= MIN_SPEED_EPSILON) {
      AerodynamicVector3 net = new AerodynamicVector3(0.0, 0.0, buoyancyZ);
      return new AerodynamicForceResult(
          AerodynamicVector3.ZERO,
          AerodynamicVector3.ZERO,
          buoyancyZ,
          net,
          spinTorque,
          0.0,
          0.0,
          0.0,
          0.0);
    }

    double reynolds =
        MorrisonDragModel.reynoldsNumber(
            speed, preset.diameterMeters(), rho, preset.dynamicViscosityPascalSeconds());
    double cd = preset.dragScale() * MorrisonDragModel.sphereDragCoefficient(reynolds);
    double dynamicPressureArea = 0.5 * rho * area * speed * speed;
    AerodynamicVector3 dragForce = velocityMetersPerSecond.scale(-dynamicPressureArea * cd / speed);

    double spinParam = (omegaMag * radius) / speed;
    double cl =
        preset.maxLiftCoefficient() * (1.0 - Math.exp(-preset.liftSaturationSlope() * spinParam));

    AerodynamicVector3 omegaCrossV = angularVelocityRadPerSec.cross(velocityMetersPerSecond);
    double crossMag = omegaCrossV.magnitude();
    AerodynamicVector3 magnusForce = AerodynamicVector3.ZERO;
    if (crossMag > MIN_SPEED_EPSILON && omegaMag > MIN_SPEED_EPSILON) {
      double sinAngle = crossMag / (omegaMag * speed);
      double magnusMag = dynamicPressureArea * cl * sinAngle;
      magnusForce = omegaCrossV.scale(magnusMag / crossMag);
    }

    AerodynamicVector3 netForce =
        dragForce.add(magnusForce).add(new AerodynamicVector3(0.0, 0.0, buoyancyZ));

    return new AerodynamicForceResult(
        dragForce, magnusForce, buoyancyZ, netForce, spinTorque, reynolds, cd, cl, spinParam);
  }

  /**
   * Advances a 3D projectile flight state by {@code dtSeconds} using 4th-order Runge-Kutta.
   *
   * @param state initial projectile flight state
   * @param dtSeconds positive integration time step in seconds
   * @return updated projectile flight state after {@code dtSeconds}
   */
  public ProjectileFlightState stepRk4(ProjectileFlightState state, double dtSeconds) {
    Objects.requireNonNull(state, "state must not be null");
    if (!Double.isFinite(dtSeconds) || dtSeconds <= 0.0) {
      throw new IllegalArgumentException("dtSeconds must be finite and > 0");
    }

    StateDerivative k1 = derivative(state);
    StateDerivative k2 = derivative(advance(state, k1, 0.5 * dtSeconds));
    StateDerivative k3 = derivative(advance(state, k2, 0.5 * dtSeconds));
    StateDerivative k4 = derivative(advance(state, k3, dtSeconds));

    AerodynamicVector3 nextPos =
        combineRk4(state.positionMeters(), k1.dp, k2.dp, k3.dp, k4.dp, dtSeconds);
    AerodynamicVector3 nextVel =
        combineRk4(state.velocityMetersPerSecond(), k1.dv, k2.dv, k3.dv, k4.dv, dtSeconds);
    AerodynamicVector3 nextOmega =
        combineRk4(state.angularVelocityRadPerSec(), k1.dw, k2.dw, k3.dw, k4.dw, dtSeconds);

    return new ProjectileFlightState(nextPos, nextVel, nextOmega);
  }

  private StateDerivative derivative(ProjectileFlightState state) {
    AerodynamicForceResult forces =
        evaluate(state.velocityMetersPerSecond(), state.angularVelocityRadPerSec());
    double effMass = preset.effectiveTranslationalMassKilograms();
    AerodynamicVector3 gravityForce =
        new AerodynamicVector3(0.0, 0.0, -preset.massKilograms() * gravityMetersPerSecondSquared);
    AerodynamicVector3 linearAccel =
        forces.netForceNewtons().add(gravityForce).scale(1.0 / effMass);
    AerodynamicVector3 angularAccel =
        forces.spinDecayTorqueNewtonMeters().scale(1.0 / preset.momentOfInertiaKgMetersSquared());
    return new StateDerivative(state.velocityMetersPerSecond(), linearAccel, angularAccel);
  }

  private static ProjectileFlightState advance(
      ProjectileFlightState base, StateDerivative deriv, double dt) {
    return new ProjectileFlightState(
        base.positionMeters().add(deriv.dp.scale(dt)),
        base.velocityMetersPerSecond().add(deriv.dv.scale(dt)),
        base.angularVelocityRadPerSec().add(deriv.dw.scale(dt)));
  }

  private static AerodynamicVector3 combineRk4(
      AerodynamicVector3 base,
      AerodynamicVector3 k1,
      AerodynamicVector3 k2,
      AerodynamicVector3 k3,
      AerodynamicVector3 k4,
      double dt) {
    AerodynamicVector3 weighted = k1.add(k2.scale(2.0)).add(k3.scale(2.0)).add(k4);
    return base.add(weighted.scale(dt / 6.0));
  }

  private record StateDerivative(
      AerodynamicVector3 dp, AerodynamicVector3 dv, AerodynamicVector3 dw) {}
}
