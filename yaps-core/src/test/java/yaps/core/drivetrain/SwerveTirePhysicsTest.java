// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.drivetrain;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Verification tests for FRC swerve tire-carpet friction models, steering scrub torque, 3D CG
 * normal-load weight transfer, and wheel-slip odometry decoupling.
 */
@SuppressWarnings("deprecation") // Also covers the older names.
public final class SwerveTirePhysicsTest {

  private static final double GRAVITY = 9.80665;

  @Test
  void weightTransferConservesTotalNormalLoadAndDetectsTipping() {
    final WeightTransferModel model = new WeightTransferModel(60.0, 0.35, 0.60, 0.60, GRAVITY);
    final double[] loads = new double[4];

    // Moderate forward acceleration: front unloads, rear loads, sum equals m * g.
    final boolean liftedModerate = model.computeNormalForces(4.0, 0.0, loads);
    assertFalse(liftedModerate);
    final double sum = loads[0] + loads[1] + loads[2] + loads[3];
    assertEquals(60.0 * GRAVITY, sum, 1e-9);
    assertEquals(loads[WeightTransferModel.FRONT_LEFT], loads[WeightTransferModel.FRONT_RIGHT]);
    assertTrue(loads[WeightTransferModel.BACK_LEFT] > loads[WeightTransferModel.FRONT_LEFT]);

    // Extreme lateral acceleration with raised CG lifts inside wheels cleanly to 0 N.
    final WeightTransferModel highCgModel =
        new WeightTransferModel(60.0, 0.90, 0.60, 0.60, GRAVITY);
    final boolean liftedExtreme = highCgModel.computeNormalForces(0.0, 8.0, loads);
    assertTrue(liftedExtreme);
    assertEquals(0.0, loads[WeightTransferModel.FRONT_LEFT], 1e-12);
    assertEquals(0.0, loads[WeightTransferModel.BACK_LEFT], 1e-12);
    assertTrue(loads[WeightTransferModel.FRONT_RIGHT] > 0.0);

    // Lifted wheels hand over their load, but the robot does not get heavier.
    for (final double[] accel : new double[][] {{0.0, 8.0}, {12.0, 0.0}, {-9.0, 7.0}}) {
      assertTrue(highCgModel.computeNormalForces(accel[0], accel[1], loads));
      assertEquals(60.0 * GRAVITY, loads[0] + loads[1] + loads[2] + loads[3], 1e-9);
    }
  }

  @Test
  void staticGripLimitKeepsDirectionAndStopsAtTheEllipse() {
    final SwerveWheelPreset wheel = SwerveWheelPreset.BILLET_BLUE_NITRILE;
    final AnisotropicFrictionCircleTireModel model = new AnisotropicFrictionCircleTireModel(wheel);
    final TireForceResult result = new TireForceResult();
    final double load = 140.0;
    final double maxX = wheel.staticFrictionLongitudinal() * load;
    final double maxY = wheel.staticFrictionLateral() * load;

    model.limitToStaticGrip(load, 50.0, -40.0, result);
    assertEquals(50.0, result.longitudinalForceNewtons(), 1e-12);
    assertEquals(-40.0, result.lateralForceNewtons(), 1e-12);
    assertFalse(result.isSlipping());

    model.limitToStaticGrip(load, 900.0, -600.0, result);
    final double x = result.longitudinalForceNewtons();
    final double y = result.lateralForceNewtons();
    assertEquals(1.0, (x / maxX) * (x / maxX) + (y / maxY) * (y / maxY), 1e-12);
    assertEquals(-600.0 / 900.0, y / x, 1e-12);
    assertTrue(result.isSlipping());

    model.limitToStaticGrip(0.0, 900.0, -600.0, result);
    assertEquals(0.0, result.longitudinalForceNewtons());
    assertEquals(0.0, result.lateralForceNewtons());
  }

  @Test
  void anisotropicFrictionCircleRespectsEllipseAndAttenuatesScrubWhenRolling() {
    final SwerveWheelPreset wheel = SwerveWheelPreset.BILLET_BLUE_NITRILE;
    final AnisotropicFrictionCircleTireModel model = new AnisotropicFrictionCircleTireModel(wheel);
    final TireForceResult result = new TireForceResult();
    final double normalLoad = 150.0;

    // Combined diagonal slip must stay inside the static friction ellipse.
    model.computeContactForce(normalLoad, -2.0, 1.5, 1.0, 3.0, 0.001, result);
    final double maxFx = wheel.staticFrictionLongitudinal() * normalLoad;
    final double maxFy = wheel.staticFrictionLateral() * normalLoad;
    final double ellipse =
        StrictMath.hypot(
            result.longitudinalForceNewtons() / maxFx, result.lateralForceNewtons() / maxFy);
    assertTrue(ellipse <= 1.0 + 1e-12);
    assertTrue(result.longitudinalForceNewtons() > 0.0);
    assertTrue(result.lateralForceNewtons() < 0.0);

    // Stationary steering scrub torque must exceed rolling scrub torque.
    final TireForceResult stationaryScrub = new TireForceResult();
    final TireForceResult rollingScrub = new TireForceResult();
    model.computeContactForce(normalLoad, 0.0, 0.0, 0.0, 5.0, 0.001, stationaryScrub);
    model.computeContactForce(normalLoad, 0.0, 0.0, 3.0, 5.0, 0.001, rollingScrub);
    assertTrue(
        StrictMath.abs(stationaryScrub.scrubTorqueNm())
            > StrictMath.abs(rollingScrub.scrubTorqueNm()) * 3.0);

    // Zero normal load (lifted wheel) produces zero force and zero scrub torque.
    model.computeContactForce(0.0, -3.0, 2.0, 2.0, 5.0, 0.001, result);
    assertEquals(0.0, result.longitudinalForceNewtons(), 1e-12);
    assertEquals(0.0, result.lateralForceNewtons(), 1e-12);
    assertEquals(0.0, result.scrubTorqueNm(), 1e-12);
  }

  @Test
  void pullTestPresetsKeepMeasuredFrictionAndLimitTireForce() {
    // Static coefficients of the Spectrum 3847 pull tests, as recorded in maple-sim COTS.java.
    assertEquals(1.426, SwerveWheelPreset.NEOPRENE_TREAD.staticFrictionLongitudinal());
    assertEquals(
        1.542, SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM.staticFrictionLongitudinal());
    assertEquals(1.916, SwerveWheelPreset.VEX_GRIP_V2.staticFrictionLongitudinal());
    assertEquals(2.106, SwerveWheelPreset.PRINTED_TPU_90A.staticFrictionLongitudinal());
    assertEquals(1.15, SwerveWheelPreset.BILLET_BLUE_NITRILE.staticFrictionLongitudinal());

    final double normalLoad = 150.0;
    for (final SwerveWheelPreset wheel :
        List.of(
            SwerveWheelPreset.NEOPRENE_TREAD,
            SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM,
            SwerveWheelPreset.VEX_GRIP_V2,
            SwerveWheelPreset.PRINTED_TPU_90A)) {
      assertTrue(wheel.kineticFrictionLongitudinal() < wheel.staticFrictionLongitudinal());
      assertTrue(wheel.staticFrictionLateral() < wheel.staticFrictionLongitudinal());
      assertTrue(wheel.kineticFrictionLateral() < wheel.staticFrictionLateral());

      final TireForceResult result = new TireForceResult();
      new AnisotropicFrictionCircleTireModel(wheel)
          .computeContactForce(normalLoad, -2.0, 0.0, 1.0, 0.0, 0.001, result);
      final double coefficient = result.longitudinalForceNewtons() / normalLoad;
      assertTrue(coefficient <= wheel.staticFrictionLongitudinal() + 1e-12, wheel.name());
      assertTrue(coefficient >= wheel.kineticFrictionLongitudinal() - 1e-12, wheel.name());
    }
  }

  @Test
  void lugreBristleModelIsWellPosedAtZeroVelocityAndStableOverTenThousandSteps() {
    final DynamicLugreTireModel lugre =
        new DynamicLugreTireModel(SwerveWheelPreset.COLSON_PERFORMA_FRESH);
    final TireForceResult result = new TireForceResult();

    // Zero velocity must produce finite zero force (no 1/|v| Pacejka singularity).
    lugre.computeContactForce(150.0, 0.0, 0.0, 0.0, 0.0, 0.001, result);
    assertTrue(Double.isFinite(result.longitudinalForceNewtons()));
    assertEquals(0.0, result.longitudinalForceNewtons(), 1e-12);

    // 10,000 substeps (10 s @ 1 kHz) under steady wheelspin must stay finite and bounded.
    for (int step = 0; step < 10_000; step++) {
      lugre.computeContactForce(150.0, -1.5, 0.4, 2.0, 0.0, 0.001, result);
      assertTrue(Double.isFinite(result.longitudinalForceNewtons()));
      assertTrue(Double.isFinite(result.lateralForceNewtons()));
    }
    assertTrue(result.longitudinalForceNewtons() > 50.0);
    assertTrue(result.isSlipping());
  }

  @Test
  void excessiveDriveTorqueCausesWheelSlipAndOdometryDrift() {
    final SwerveWheelPreset wheel = SwerveWheelPreset.COLSON_PERFORMA_WORN;
    final AnisotropicFrictionCircleTireModel tire = new AnisotropicFrictionCircleTireModel(wheel);
    final TireForceResult force = new TireForceResult();

    final double dt = 0.001;
    final double wheelRadius = wheel.radiusMeters();
    final double wheelInertia = 0.0025;
    final double cornerChassisMass = 15.0;
    final double unloadedNormalForce = 80.0;
    final double commandedDriveTorque = 12.0; // Exceeds mu * Fz * r_w (~2.6 N*m).

    double wheelOmega = 0.0;
    double chassisVelocity = 0.0;
    double encoderDistance = 0.0;
    double groundTruthDistance = 0.0;

    for (int step = 0; step < 500; step++) {
      final double relativeSlip = chassisVelocity - wheelOmega * wheelRadius;
      tire.computeContactForce(
          unloadedNormalForce, relativeSlip, 0.0, chassisVelocity, 0.0, dt, force);
      final double tractionForce = force.longitudinalForceNewtons();
      final double wheelAlpha = (commandedDriveTorque - tractionForce * wheelRadius) / wheelInertia;
      wheelOmega += wheelAlpha * dt;
      chassisVelocity += (tractionForce / cornerChassisMass) * dt;
      encoderDistance += (wheelOmega * wheelRadius) * dt;
      groundTruthDistance += chassisVelocity * dt;
    }

    assertTrue(
        encoderDistance > groundTruthDistance * 1.5,
        "Wheelspin under excessive torque must decouple encoder odometry from ground truth");
  }
}
