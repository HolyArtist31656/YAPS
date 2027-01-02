// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Locale;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.aerodynamics.AerodynamicForceResult;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.AerodynamicsMode;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel.ProjectileFlightState;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.config.RobotSimConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/**
 * Checks balls with up to 350 rad/s of spin: the lift and the spin decay against their formulas,
 * the flight in MuJoCo against the analytical model, and the rotation from two field origins.
 */
@SuppressWarnings("deprecation") // Drives the engine that SimWorld wraps.
final class HighSpinMagnusAndOrientedPoseParityTest {

  private static final ProjectileAerodynamicsPreset FUEL = ProjectileAerodynamicsPreset.FUEL_SPHERE;
  private static final double RHO = 1.225;
  private static final double RADIUS = 0.075;
  private static final double MASS = 0.2155;
  private static final double MAX_LIFT = 0.45;
  private static final double FUEL_SLOPE = 2.2;

  /** A much steeper lift curve than that of FUEL, which levels off almost at once. */
  private static final double STEEP_SLOPE = 4.10;

  private static final double HIGHEST_SPIN = 350.0;
  private static final int SPIN_STEP = 50;

  /** Index of the Magnus coefficient in MuJoCo's geom_fluid. */
  private static final int MAGNUS = 5;

  private static ProjectileAerodynamicsPreset fuelWith(final double liftSlope, final double rho) {
    return new ProjectileAerodynamicsPreset(
        "test_ball",
        FUEL.massKilograms(),
        FUEL.diameterMeters(),
        FUEL.momentOfInertiaKgMetersSquared(),
        FUEL.dragScale(),
        FUEL.maxLiftCoefficient(),
        liftSlope,
        FUEL.spinDecayCoefficient(),
        rho,
        FUEL.dynamicViscosityPascalSeconds());
  }

  /** Size of the lift when the spin is at a right angle to the velocity. */
  private static double lift(final double slope, final double speed, final double spin) {
    double coefficient = MAX_LIFT * (1.0 - Math.exp(-slope * RADIUS * spin / speed));
    return 0.5 * RHO * Math.PI * RADIUS * RADIUS * speed * speed * coefficient;
  }

  // Formulas

  @ParameterizedTest
  @ValueSource(doubles = {FUEL_SLOPE, STEEP_SLOPE})
  void liftFollowsTheSaturatingCurveForBackspinAndTopspin(final double slope) {
    assertEquals(MAX_LIFT, FUEL.maxLiftCoefficient(), 0.0);
    assertEquals(FUEL_SLOPE, FUEL.liftSaturationSlope(), 0.0);
    ProjectileAerodynamicsModel model = new ProjectileAerodynamicsModel(fuelWith(slope, RHO));
    for (double speed : new double[] {2.0, 10.0, 25.0}) {
      AerodynamicVector velocity = new AerodynamicVector(speed, 0.0, 0.0);
      for (double spin = 0.0; spin <= HIGHEST_SPIN; spin += SPIN_STEP) {
        double expected = lift(slope, speed, spin);
        String shot = speed + " m/s, " + spin + " rad/s";
        assertEquals(
            expected,
            model
                .evaluate(velocity, new AerodynamicVector(0.0, -spin, 0.0))
                .magnusForceNewtons()
                .z(),
            1e-12,
            "backspin, " + shot);
        assertEquals(
            -expected,
            model
                .evaluate(velocity, new AerodynamicVector(0.0, spin, 0.0))
                .magnusForceNewtons()
                .z(),
            1e-12,
            "topspin, " + shot);
      }
    }
  }

  @Test
  void spinDecayTorqueIsQuadraticAndOpposesTheSpin() {
    // The preset refers its coefficient to pi R^5, and this formula refers it to R^5 / 2.
    double momentCoefficient = 2.0 * Math.PI * FUEL.spinDecayCoefficient();
    ProjectileAerodynamicsModel model = new ProjectileAerodynamicsModel(FUEL);
    AerodynamicVector velocity = new AerodynamicVector(7.0, 0.0, 7.0);
    for (double spin = -HIGHEST_SPIN; spin <= HIGHEST_SPIN; spin += SPIN_STEP) {
      double expected =
          -0.5 * RHO * Math.pow(RADIUS, 5) * momentCoefficient * Math.abs(spin) * spin;
      AerodynamicVector torque =
          model
              .evaluate(velocity, new AerodynamicVector(0.0, spin, 0.0))
              .spinDecayTorqueNewtonMeters();
      assertEquals(expected, torque.y(), 1e-15, spin + " rad/s");
      assertEquals(0.0, torque.x(), 0.0);
      assertEquals(0.0, torque.z(), 0.0);
    }
  }

  @Test
  void aSteepLiftCurveKeepsItsSignAndNeverOverflows() {
    // With the wrong sign in the exponent, the lift would be infinite in most of these cases.
    ProjectileAerodynamicsModel model = new ProjectileAerodynamicsModel(fuelWith(STEEP_SLOPE, RHO));
    for (double speed : new double[] {1e-12, 1e-8, 1e-3, 1.0, 10.0, 60.0}) {
      for (double spin : new double[] {1e-12, 1e-3, 1.0, HIGHEST_SPIN, 1e6}) {
        for (double sign : new double[] {-1.0, 1.0}) {
          AerodynamicForceResult forces =
              model.evaluate(
                  new AerodynamicVector(speed, 0.0, 0.0),
                  new AerodynamicVector(0.0, sign * spin, 0.0));
          String shot = speed + " m/s, " + sign * spin + " rad/s";
          assertTrue(forces.liftCoefficient() >= 0.0 && forces.liftCoefficient() <= MAX_LIFT, shot);
          assertTrue(sign * forces.magnusForceNewtons().z() <= 0.0, shot);
          double highest = 0.5 * RHO * Math.PI * RADIUS * RADIUS * speed * speed * MAX_LIFT;
          assertTrue(forces.magnusForceNewtons().magnitude() <= highest * (1.0 + 1e-12), shot);
        }
      }
    }
  }

  // Air density

  @ParameterizedTest
  @ValueSource(doubles = {0.0, -0.0, -1.225, Double.NaN, Double.POSITIVE_INFINITY})
  void aPresetWithoutPositiveAirDensityIsRefused(final double rho) {
    String message =
        String.valueOf(
            assertThrows(IllegalArgumentException.class, () -> fuelWith(FUEL_SLOPE, rho))
                .getMessage());
    assertTrue(message.contains("airDensityKgPerCubicMeter"), message);
  }

  @Test
  void almostNoAirGivesABallisticFlight() {
    ProjectileAerodynamicsModel model =
        new ProjectileAerodynamicsModel(fuelWith(STEEP_SLOPE, 1e-12));
    ProjectileFlightState state = launchState(-HIGHEST_SPIN);
    for (int i = 0; i < 1000; i++) {
      state = model.stepRk4(state, 0.001);
    }
    assertEquals(START_X + LAUNCH_VX, state.positionMeters().x(), 1e-3);
    assertEquals(
        START_Z + LAUNCH_VZ - 0.5 * ProjectileAerodynamicsModel.STANDARD_GRAVITY_MPS2,
        state.positionMeters().z(),
        1e-3);
    assertEquals(-HIGHEST_SPIN, state.angularVelocityRadPerSec().y(), 1e-6);
  }

  @Test
  void mujocoRefusesTheLiftWithoutAirAndKeepsRunning() {
    try (NativePhysicsBridge bridge = openBall(0.0)) {
      String message =
          String.valueOf(
              assertThrows(
                      IllegalStateException.class,
                      () -> bridge.setBallLift(0, MAX_LIFT, FUEL_SLOPE))
                  .getMessage());
      assertTrue(message.contains("air density"), message);
      // Nothing is left half changed: the ball keeps flying straight, without lift or drag.
      bridge.setBodyVelocity(0, 10.0, 0.0, 0.0, 0.0, -HIGHEST_SPIN, 0.0);
      bridge.step(0.02);
      double[] state = bodyState(bridge);
      assertEquals(10.0, state[7], 1e-3);
      assertEquals(0.0, state[9], 1e-3);
    }
  }

  // Flight in MuJoCo

  private static final double START_X = 4.0;
  private static final double START_Y = 1.0;
  private static final double START_Z = 3.0;
  private static final double LAUNCH_VX = 10.0 * Math.cos(Math.toRadians(40.0));
  private static final double LAUNCH_VZ = 10.0 * Math.sin(Math.toRadians(40.0));

  private static ProjectileFlightState launchState(final double wy) {
    return new ProjectileFlightState(
        new AerodynamicVector(START_X, START_Y, START_Z),
        new AerodynamicVector(LAUNCH_VX, 0.0, LAUNCH_VZ),
        new AerodynamicVector(0.0, wy, 0.0));
  }

  private static YapsWorld open(final AerodynamicsMode mode) {
    return YapsWorld.open(
        NativeLibraryTestSupport.requireMujoco(),
        new SimWorldConfig(new RobotSimConfig())
            .withGamePieceCount(1)
            .withAerodynamics(mode)
            .toWorldSetup());
  }

  /** Returns the largest distance between MuJoCo and the model in the first second of a shot. */
  private static double largestError(final YapsWorld world, final double wy) {
    world.launchGamePiece(0, START_X, START_Y, START_Z, LAUNCH_VX, 0.0, LAUNCH_VZ, 0.0, wy, 0.0);
    ProjectileAerodynamicsModel model = new ProjectileAerodynamicsModel(FUEL);
    ProjectileFlightState state = launchState(wy);
    double largest = 0.0;
    for (int tick = 0; tick < 50; tick++) {
      world.stepRobotPeriod();
      for (int i = 0; i < 20; i++) {
        state = model.stepRk4(state, 0.001);
      }
      AerodynamicVector expected = state.positionMeters();
      if (expected.z() < 2.0 * RADIUS) {
        break;
      }
      TelemetryPose actual = world.gamePiecePoseBlueOrigin(0);
      largest =
          Math.max(
              largest,
              Math.hypot(
                  Math.hypot(actual.xMeters() - expected.x(), actual.yMeters() - expected.y()),
                  actual.zMeters() - expected.z()));
    }
    return largest;
  }

  @Test
  void wholeTrajectoriesMatchTheModelFromTopspinToBackspin() {
    try (YapsWorld world = open(AerodynamicsMode.SATURATING_NATHAN)) {
      assertEquals(0.0, world.gamePieceFluidCoefficients(0)[MAGNUS], 0.0);
      for (double wy = -HIGHEST_SPIN; wy <= HIGHEST_SPIN; wy += SPIN_STEP) {
        double error = largestError(world, wy);
        assertTrue(error < 0.03, "wy " + wy + " rad/s is off by " + error + " m");
      }
    }
  }

  @Test
  void theLinearLiftMissesTheModelAtHighSpin() {
    // Shows that the test above can tell the two kinds of lift apart.
    try (YapsWorld world = open(AerodynamicsMode.LINEAR_MAGNUS)) {
      assertTrue(largestError(world, -HIGHEST_SPIN) > 0.3);
      assertTrue(largestError(world, HIGHEST_SPIN) > 0.3);
    }
  }

  private static NativePhysicsBridge openBall(final double rho) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            NativeLibraryTestSupport.requireMujoco(),
            new PhysicsKernelConfig().withGravityMetersPerSecondSquared(0.0));
    try {
      bridge.loadMjcf(
          String.format(
              Locale.ROOT,
              "<mujoco><option gravity='0 0 0' density='%.4f'/><worldbody><body><freejoint/>"
                  + "<geom type='sphere' size='%.4f' mass='%.4f' fluidshape='ellipsoid'"
                  + " fluidcoef='0 0 0 0 0.8'/></body></worldbody></mujoco>",
              rho,
              RADIUS,
              MASS));
      return bridge;
    } catch (RuntimeException ex) {
      bridge.close();
      throw ex;
    }
  }

  private static double[] bodyState(final NativePhysicsBridge bridge) {
    double[] state = new double[NativePhysicsBridge.BODY_STATE_VALUES];
    bridge.copyBodyState(0, state);
    return state;
  }

  @Test
  void mujocoKeepsTheSignOfASteepLiftAndStaysFinite() {
    double stepSeconds = 0.001;
    double inertia = MASS + FUEL.addedMassKilograms();
    try (NativePhysicsBridge bridge = openBall(RHO)) {
      bridge.setBallLift(0, MAX_LIFT, STEEP_SLOPE);
      for (double speed : new double[] {1e-6, 0.1, 10.0, 40.0}) {
        for (double wy : new double[] {-HIGHEST_SPIN, -50.0, 50.0, HIGHEST_SPIN}) {
          bridge.setBodyPose(0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, true);
          bridge.setBodyVelocity(0, speed, 0.0, 0.0, 0.0, wy, 0.0);
          bridge.step(stepSeconds);
          double expected =
              -Math.signum(wy) * lift(STEEP_SLOPE, speed, Math.abs(wy)) * stepSeconds / inertia;
          assertEquals(expected, bodyState(bridge)[9], 1e-9, speed + " m/s, wy " + wy + " rad/s");
        }
      }
    }
  }

  // Rotation

  private static double turnedAngle(final double spin, final double seconds) {
    double decay =
        FUEL.spinDecayCoefficient()
            * RHO
            * Math.PI
            * Math.pow(RADIUS, 5)
            / FUEL.momentOfInertiaKgMetersSquared();
    return Math.log1p(decay * spin * seconds) / decay;
  }

  private static void assertSameRotation(
      final Quaternion expected, final Quaternion actual, final String message) {
    // The same rotation has two quaternions with opposite signs.
    double halfAngle = Math.acos(Math.min(1.0, Math.abs(expected.dot(actual))));
    assertEquals(0.0, 2.0 * halfAngle, 0.03, message + ": " + expected + " and " + actual);
  }

  /**
   * FieldOrigin.BLUE is the blue corner. Seen from Center/Red, the same ball is turned by another
   * 180 degrees around Z, which turns (w, x, y, z) into (-z, -y, x, w).
   */
  @ParameterizedTest
  @ValueSource(doubles = {-HIGHEST_SPIN, -20.0, 20.0, HIGHEST_SPIN})
  void rotationIsRightFromTheBlueCornerAndFromCenterRed(final double wy) {
    try (SimWorld world =
        new SimWorld(
            new SimWorldConfig(new RobotSimConfig())
                .withSeasonField("rebuilt")
                .withGamePieceCount(1)
                .withFieldOrigin(FieldOrigin.BLUE)
                .withAerodynamics(AerodynamicsMode.SATURATING_NATHAN)
                .withNativeRequired(true),
            NativeLibraryTestSupport.requireMujoco())) {
      SimGamePieces pieces = world.getGamePieces();
      pieces.launch(
          0,
          new Translation3d(6.5, 1.0, 2.5),
          new Translation3d(2.0, 0.0, 2.0),
          new Translation3d(0.0, wy, 0.0));
      for (int tick = 1; tick <= 10; tick++) {
        world.simIterate();
        double half = 0.5 * Math.signum(wy) * turnedAngle(Math.abs(wy), 0.02 * tick);
        double c = Math.cos(half);
        double s = Math.sin(half);
        Pose3d blue = pieces.getOrientedPoses(FieldOrigin.BLUE).get(0);
        Pose3d red = pieces.getOrientedPoses(FieldOrigin.CENTER_RED).get(0);
        assertSameRotation(
            new Quaternion(c, 0.0, s, 0.0), blue.getRotation().getQuaternion(), "blue " + tick);
        assertSameRotation(
            new Quaternion(0.0, -s, 0.0, c), red.getRotation().getQuaternion(), "red " + tick);
        // The 2026 field is 16.54048 m by 8.06958 m.
        assertEquals(8.27024 - blue.getX(), red.getX(), 1e-9);
        assertEquals(4.03479 - blue.getY(), red.getY(), 1e-9);
        assertEquals(blue.getZ(), red.getZ(), 1e-12);
      }
    }
  }
}
