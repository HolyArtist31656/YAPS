// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

import java.util.Objects;

/**
 * High-fidelity 2D LuGre dynamic bristle friction model for swerve tires on loop-pile FRC carpet.
 *
 * <p>Well-posed at zero velocity, captures Stribeck stick-slip breakaway and transient relaxation,
 * and integrates stiff bristle deflection using an unconditionally stable semi-implicit exponential
 * update at 1 kHz.
 */
public final class DynamicLugreTireModel implements TireContactModel {

  private static final double BRISTLE_STIFFNESS_PER_METER = 120.0;
  private static final double BRISTLE_DAMPING_SEC_PER_METER = 1.8;
  private static final double VISCOUS_FRICTION_SEC_PER_METER = 0.02;
  private static final double STRIBECK_VELOCITY_MPS = 0.20;
  private static final double SCRUB_REGULARIZATION_RPS = 0.25;
  private static final double SCRUB_ROLLING_ATTENUATION_MPS = 0.50;

  private final SwerveWheelPreset wheel;
  private double bristleDeflectionXMeters;
  private double bristleDeflectionYMeters;

  /**
   * Creates a stateful 2D LuGre bristle tire model for a single swerve module.
   *
   * @param wheel validated FRC wheel preset
   */
  public DynamicLugreTireModel(final SwerveWheelPreset wheel) {
    this.wheel = Objects.requireNonNull(wheel, "wheel");
  }

  /** Resets internal bristle deflections to zero. */
  public void resetState() {
    bristleDeflectionXMeters = 0.0;
    bristleDeflectionYMeters = 0.0;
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
      resetState();
      output.clear();
      return;
    }

    final double slipSpeed = StrictMath.hypot(relativeLongitudinalMps, relativeLateralMps);
    final double stribeckDecay =
        StrictMath.exp(-StrictMath.pow(slipSpeed / STRIBECK_VELOCITY_MPS, 2.0));
    final double gX =
        wheel.kineticFrictionLongitudinal()
            + (wheel.staticFrictionLongitudinal() - wheel.kineticFrictionLongitudinal())
                * stribeckDecay;
    final double gY =
        wheel.kineticFrictionLateral()
            + (wheel.staticFrictionLateral() - wheel.kineticFrictionLateral()) * stribeckDecay;

    final double zDotX = updateBristleX(relativeLongitudinalMps, gX, dtSeconds);
    final double zDotY = updateBristleY(relativeLateralMps, gY, dtSeconds);

    double forceX =
        -(BRISTLE_STIFFNESS_PER_METER * bristleDeflectionXMeters
                + BRISTLE_DAMPING_SEC_PER_METER * zDotX
                + VISCOUS_FRICTION_SEC_PER_METER * relativeLongitudinalMps)
            * normalForceNewtons;
    double forceY =
        -(BRISTLE_STIFFNESS_PER_METER * bristleDeflectionYMeters
                + BRISTLE_DAMPING_SEC_PER_METER * zDotY
                + VISCOUS_FRICTION_SEC_PER_METER * relativeLateralMps)
            * normalForceNewtons;

    final double maxForceX = wheel.staticFrictionLongitudinal() * normalForceNewtons;
    final double maxForceY = wheel.staticFrictionLateral() * normalForceNewtons;
    final double ellipseNorm = StrictMath.hypot(forceX / maxForceX, forceY / maxForceY);
    if (ellipseNorm > 1.0) {
      forceX /= ellipseNorm;
      forceY /= ellipseNorm;
    }

    final double rollingFactor =
        1.0 / (1.0 + StrictMath.abs(rollingSpeedMps) / SCRUB_ROLLING_ATTENUATION_MPS);
    final double scrubTorque =
        -wheel.scrubFrictionCoefficient()
            * normalForceNewtons
            * wheel.effectiveScrubRadiusMeters()
            * rollingFactor
            * StrictMath.tanh(azimuthVelocityRps / SCRUB_REGULARIZATION_RPS);

    output.set(forceX, forceY, scrubTorque, slipSpeed > STRIBECK_VELOCITY_MPS);
  }

  private double updateBristleX(final double vRel, final double slidingFriction, final double dt) {
    final double decayRate = (BRISTLE_STIFFNESS_PER_METER * StrictMath.abs(vRel)) / slidingFriction;
    final double prevZ = bristleDeflectionXMeters;
    if (decayRate < 1e-9) {
      bristleDeflectionXMeters = prevZ + vRel * dt;
    } else {
      final double steadyState = vRel / decayRate;
      final double expFactor = StrictMath.exp(-decayRate * dt);
      bristleDeflectionXMeters = steadyState + (prevZ - steadyState) * expFactor;
    }
    return (bristleDeflectionXMeters - prevZ) / dt;
  }

  private double updateBristleY(final double vRel, final double slidingFriction, final double dt) {
    final double decayRate = (BRISTLE_STIFFNESS_PER_METER * StrictMath.abs(vRel)) / slidingFriction;
    final double prevZ = bristleDeflectionYMeters;
    if (decayRate < 1e-9) {
      bristleDeflectionYMeters = prevZ + vRel * dt;
    } else {
      final double steadyState = vRel / decayRate;
      final double expFactor = StrictMath.exp(-decayRate * dt);
      bristleDeflectionYMeters = steadyState + (prevZ - steadyState) * expFactor;
    }
    return (bristleDeflectionYMeters - prevZ) / dt;
  }
}
