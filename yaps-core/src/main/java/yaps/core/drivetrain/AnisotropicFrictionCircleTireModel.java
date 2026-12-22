// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

import java.util.Objects;

/**
 * Anisotropic Stribeck friction-circle tire-carpet contact model with zero-velocity tanh
 * regularization and speed-attenuated steering scrub torque.
 */
public final class AnisotropicFrictionCircleTireModel implements TireContactModel {

  private static final double SLIP_REGULARIZATION_MPS = 0.05;
  private static final double STRIBECK_VELOCITY_MPS = 0.25;
  private static final double SCRUB_REGULARIZATION_RPS = 0.25;
  private static final double SCRUB_ROLLING_ATTENUATION_MPS = 0.50;

  private final SwerveWheelPreset wheel;

  /**
   * Creates an anisotropic Stribeck friction-circle model for the specified wheel preset.
   *
   * @param wheel validated FRC wheel preset
   */
  public AnisotropicFrictionCircleTireModel(final SwerveWheelPreset wheel) {
    this.wheel = Objects.requireNonNull(wheel, "wheel");
  }

  @Override
  public void computeContactForce(
      final double normalForceNewtons,
      final double relativeLongitudinalMps,
      final double relativeLateralMps,
      final double rollingSpeedMps,
      final double azimuthVelocityRps,
      final double dtSeconds,
      final TireForceResult output) {
    Objects.requireNonNull(output, "output");
    if (!Double.isFinite(normalForceNewtons)
        || !Double.isFinite(relativeLongitudinalMps)
        || !Double.isFinite(relativeLateralMps)
        || !Double.isFinite(rollingSpeedMps)
        || !Double.isFinite(azimuthVelocityRps)
        || !Double.isFinite(dtSeconds)
        || dtSeconds <= 0.0) {
      throw new IllegalArgumentException("Tire contact inputs must be finite with dtSeconds > 0");
    }

    if (normalForceNewtons <= 0.0) {
      output.clear();
      return;
    }

    final double slipSpeed = StrictMath.hypot(relativeLongitudinalMps, relativeLateralMps);
    final double stribeckDecay =
        StrictMath.exp(-StrictMath.pow(slipSpeed / STRIBECK_VELOCITY_MPS, 2.0));
    final double muX =
        wheel.kineticFrictionLongitudinal()
            + (wheel.staticFrictionLongitudinal() - wheel.kineticFrictionLongitudinal())
                * stribeckDecay;
    final double muY =
        wheel.kineticFrictionLateral()
            + (wheel.staticFrictionLateral() - wheel.kineticFrictionLateral()) * stribeckDecay;

    final double maxForceX = muX * normalForceNewtons;
    final double maxForceY = muY * normalForceNewtons;

    final double forceX;
    final double forceY;
    if (slipSpeed < 1e-12) {
      forceX = 0.0;
      forceY = 0.0;
    } else {
      final double smoothGain = StrictMath.tanh(slipSpeed / SLIP_REGULARIZATION_MPS);
      final double dirX = -relativeLongitudinalMps / slipSpeed;
      final double dirY = -relativeLateralMps / slipSpeed;
      final double rawX = dirX * maxForceX * smoothGain;
      final double rawY = dirY * maxForceY * smoothGain;

      // Project onto the exact anisotropic friction ellipse (Fx/FmaxX)^2 + (Fy/FmaxY)^2 <= 1.
      final double ellipseNorm = StrictMath.hypot(rawX / maxForceX, rawY / maxForceY);
      if (ellipseNorm > 1.0) {
        forceX = rawX / ellipseNorm;
        forceY = rawY / ellipseNorm;
      } else {
        forceX = rawX;
        forceY = rawY;
      }
    }

    final double rollingFactor =
        1.0 / (1.0 + StrictMath.abs(rollingSpeedMps) / SCRUB_ROLLING_ATTENUATION_MPS);
    final double scrubTorque =
        -wheel.scrubFrictionCoefficient()
            * normalForceNewtons
            * wheel.effectiveScrubRadiusMeters()
            * rollingFactor
            * StrictMath.tanh(azimuthVelocityRps / SCRUB_REGULARIZATION_RPS);

    final boolean slipping = slipSpeed > STRIBECK_VELOCITY_MPS;
    output.set(forceX, forceY, scrubTorque, slipping);
  }

  /**
   * Limits a demanded contact force to the static friction ellipse {@code (Fx / FmaxX)^2 + (Fy /
   * FmaxY)^2 <= 1}, keeping its direction.
   *
   * <p>Use this for a wheel that is held at the edge of its grip by a wheel speed loop. {@link
   * #computeContactForce} instead derives the force from a known slip speed.
   *
   * @param normalForceNewtons vertical contact load in newtons; zero or less gives zero force
   * @param demandedLongitudinalNewtons wanted force along the wheel heading in newtons
   * @param demandedLateralNewtons wanted force perpendicular to the wheel heading in newtons
   * @param output pre-allocated output container overwritten in place, marked as slipping when the
   *     demand exceeded the available grip
   */
  public void limitToStaticGrip(
      final double normalForceNewtons,
      final double demandedLongitudinalNewtons,
      final double demandedLateralNewtons,
      final TireForceResult output) {
    Objects.requireNonNull(output, "output");
    if (!Double.isFinite(normalForceNewtons)
        || !Double.isFinite(demandedLongitudinalNewtons)
        || !Double.isFinite(demandedLateralNewtons)) {
      throw new IllegalArgumentException("Tire grip inputs must be finite");
    }
    if (normalForceNewtons <= 0.0) {
      output.clear();
      return;
    }
    final double ellipseNorm =
        StrictMath.hypot(
            demandedLongitudinalNewtons / (wheel.staticFrictionLongitudinal() * normalForceNewtons),
            demandedLateralNewtons / (wheel.staticFrictionLateral() * normalForceNewtons));
    final double scale = ellipseNorm > 1.0 ? 1.0 / ellipseNorm : 1.0;
    output.set(
        demandedLongitudinalNewtons * scale,
        demandedLateralNewtons * scale,
        0.0,
        ellipseNorm > 1.0);
  }
}
