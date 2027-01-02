// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.AnisotropicFrictionCircleTireModel;
import yaps.core.drivetrain.DynamicLugreTireModel;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.drivetrain.TireContactModel;
import yaps.core.drivetrain.TireForceResult;
import yaps.core.gamepiece.CompliantIntakeRollerModel;
import yaps.core.gamepiece.CompliantIntakeRollerModel.RollerContactResult;
import yaps.core.gamepiece.GamePieceContactPreset;
import yaps.core.gamepiece.HuntCrossleyContactModel;
import yaps.core.gamepiece.HuntCrossleyContactModel.ContactForce;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.nativebridge.RigidBodySnapshot;
import yaps.core.runtime.YapsWorld;
import yaps.core.scene.SurfaceMaterial;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;
import yaps.core.sensors.BodyFrameImuModel;

/**
 * Traction circle of a swerve module that drives and steers at once, and the clearance at which a
 * lane or chute of several game pieces feeds, stalls or jams.
 *
 * <p>YAPS has no hopper class. The powered lane here is built from {@link
 * CompliantIntakeRollerModel} and {@link HuntCrossleyContactModel}, the gravity chute from MuJoCo
 * geoms. The chute tests are skipped without a MuJoCo build of the native library.
 */
@SuppressWarnings("deprecation") // Uses YapsWorld, the engine behind SimWorld.
final class YapsSwerveScrubAndHopperClearanceTest {

  private static final double SUBSTEP_SECONDS = 0.001;
  private static final double CORNER_LOAD_NEWTONS = 140.0;

  private static final List<SwerveWheelPreset> WHEELS =
      List.of(
          SwerveWheelPreset.COLSON_PERFORMA_WORN,
          SwerveWheelPreset.BILLET_BLUE_NITRILE,
          SwerveWheelPreset.PRINTED_TPU_90A,
          SwerveWheelPreset.BILLET_SPIKE_TREAD);

  /** Equal friction in every direction, for which the ellipse is a circle of radius mu * Fz. */
  private static final double CIRCLE_MU = 1.1;

  private static final SwerveWheelPreset CIRCULAR_WHEEL =
      new SwerveWheelPreset(
          "circular_test_wheel",
          0.0508,
          0.0381,
          0.026,
          CIRCLE_MU,
          CIRCLE_MU,
          CIRCLE_MU,
          CIRCLE_MU,
          1.0);

  private static final double PIECE_DIAMETER =
      2.0 * ProjectileAerodynamicsPreset.FUEL_SPHERE.radiusMeters();
  private static final double PIECE_MASS = ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms();

  private static final double ROLLER_RADIUS = 0.0254;
  private static final double ROLLER_GAP = PIECE_DIAMETER - 0.010;
  private static final double ROLLER_STIFFNESS = 2_500.0;
  private static final double ROLLER_MU = 0.85;
  private static final double ROLLER_SPEED_RAD_PER_SEC = 150.0;

  private static final CompliantIntakeRollerModel ROLLER =
      new CompliantIntakeRollerModel(ROLLER_RADIUS, ROLLER_GAP, ROLLER_STIFFNESS, ROLLER_MU, 60.0);

  // ---------------------------------------------------------------- Swerve traction circle

  @Test
  void combinedDriveAndSteerScrubStaysInsideTheTractionCircle() {
    final TireForceResult result = new TireForceResult();
    for (final SwerveWheelPreset wheel : WHEELS) {
      final AnisotropicFrictionCircleTireModel tire = new AnisotropicFrictionCircleTireModel(wheel);
      final double circleMu =
          Math.max(wheel.staticFrictionLongitudinal(), wheel.staticFrictionLateral());
      for (final double load : new double[] {1.0e-9, 5.0, CORNER_LOAD_NEWTONS, 900.0}) {
        for (int degrees = 0; degrees < 360; degrees += 5) {
          final double scrubAngle = Math.toRadians(degrees);
          for (final double wheelSpeed : new double[] {-4.0, 0.0, 0.5, 4.0}) {
            for (final double steerRate : new double[] {-20.0, 0.0, 0.1, 20.0}) {
              // The carpet passes at 2 m/s, at the scrub angle from the wheel heading. The patch
              // trails the steering axis a little, so steering also drags it sideways.
              final double slipX = 2.0 * Math.cos(scrubAngle) - wheelSpeed;
              final double slipY = 2.0 * Math.sin(scrubAngle) - 0.01 * steerRate;
              tire.computeContactForce(
                  load, slipX, slipY, wheelSpeed, steerRate, SUBSTEP_SECONDS, result);
              final String at = wheel.name() + " " + load + " N, " + degrees + " deg";
              assertInsideCircle(circleMu * load, result, at);
              assertTrue(
                  result.longitudinalForceNewtons() * slipX + result.lateralForceNewtons() * slipY
                      <= 0.0,
                  at + ": sliding must not add energy");
              assertTrue(
                  result.scrubTorqueNm() * steerRate <= 0.0, at + ": scrub must oppose steering");
              assertTrue(
                  Math.abs(result.scrubTorqueNm())
                      <= wheel.scrubFrictionCoefficient()
                          * load
                          * wheel.effectiveScrubRadiusMeters()
                          * (1.0 + 1e-12),
                  at + ": scrub torque above its friction limit");
            }
          }
        }
      }
    }
  }

  @Test
  void slidingWheelSaturatesExactlyOnTheCircleAtEveryScrubAngle() {
    final AnisotropicFrictionCircleTireModel tire =
        new AnisotropicFrictionCircleTireModel(CIRCULAR_WHEEL);
    final TireForceResult result = new TireForceResult();
    final double limit = CIRCLE_MU * CORNER_LOAD_NEWTONS;
    for (int degrees = 0; degrees < 360; degrees += 3) {
      final double angle = Math.toRadians(degrees);
      for (final double steerRate : new double[] {0.0, 15.0}) {
        tire.computeContactForce(
            CORNER_LOAD_NEWTONS,
            3.0 * Math.cos(angle),
            3.0 * Math.sin(angle),
            2.0,
            steerRate,
            SUBSTEP_SECONDS,
            result);
        // The whole budget is used, straight against the slip.
        assertEquals(-limit * Math.cos(angle), result.longitudinalForceNewtons(), 1e-9);
        assertEquals(-limit * Math.sin(angle), result.lateralForceNewtons(), 1e-9);
        assertTrue(result.isSlipping());
      }
    }
  }

  @Test
  void driveForceUsesUpTheGripThatIsLeftForCornering() {
    final AnisotropicFrictionCircleTireModel tire =
        new AnisotropicFrictionCircleTireModel(CIRCULAR_WHEEL);
    final TireForceResult result = new TireForceResult();
    final double limit = CIRCLE_MU * CORNER_LOAD_NEWTONS;
    double previousLateral = Double.POSITIVE_INFINITY;
    for (int step = 0; step <= 40; step++) {
      final double drive = 0.1 * step * limit;
      tire.limitToStaticGrip(CORNER_LOAD_NEWTONS, drive, limit, result);
      final double along = result.longitudinalForceNewtons();
      final double across = result.lateralForceNewtons();
      assertEquals(limit, Math.hypot(along, across), 1e-9);
      assertEquals(drive * across, limit * along, 1e-7, "the demand must keep its direction");
      assertTrue(across < previousLateral, "more drive force must leave less side force");
      assertEquals(step > 0, result.isSlipping());
      previousLateral = across;
    }
    // Just inside the circle nothing is taken away.
    tire.limitToStaticGrip(CORNER_LOAD_NEWTONS, 0.6 * limit, 0.79 * limit, result);
    assertEquals(0.6 * limit, result.longitudinalForceNewtons(), 1e-12);
    assertEquals(0.79 * limit, result.lateralForceNewtons(), 1e-12);
    assertFalse(result.isSlipping());
  }

  @Test
  void bristleTireStaysInsideTheCircleWhileTheModuleSweepsThroughAllAngles() {
    final TireForceResult result = new TireForceResult();
    for (final SwerveWheelPreset wheel : WHEELS) {
      final DynamicLugreTireModel tire = new DynamicLugreTireModel(wheel);
      final double limit =
          Math.max(wheel.staticFrictionLongitudinal(), wheel.staticFrictionLateral())
              * CORNER_LOAD_NEWTONS;
      double peak = 0.0;
      for (int step = 0; step < 4_000; step++) {
        final double steerRate = 10.0;
        final double angle = steerRate * step * SUBSTEP_SECONDS;
        tire.computeContactForce(
            CORNER_LOAD_NEWTONS,
            2.0 * Math.cos(angle) - 3.0,
            2.0 * Math.sin(angle),
            3.0,
            steerRate,
            SUBSTEP_SECONDS,
            result);
        assertInsideCircle(limit, result, wheel.name() + " step " + step);
        peak =
            Math.max(
                peak, Math.hypot(result.longitudinalForceNewtons(), result.lateralForceNewtons()));
      }
      assertTrue(peak > 0.7 * limit, wheel.name() + " must load the tire, peak " + peak);
    }
  }

  @Test
  void tiresStayFiniteAtExtremeSlipAndRefuseNonFiniteInput() {
    for (final TireContactModel tire :
        List.of(
            new AnisotropicFrictionCircleTireModel(CIRCULAR_WHEEL),
            new DynamicLugreTireModel(CIRCULAR_WHEEL))) {
      final TireForceResult result = new TireForceResult();
      for (final double slip : new double[] {0.0, Double.MIN_VALUE, 1e-13, 1e-6, 1e3, 1e100}) {
        tire.computeContactForce(
            CORNER_LOAD_NEWTONS, slip, -slip, slip, slip, SUBSTEP_SECONDS, result);
        assertInsideCircle(CIRCLE_MU * CORNER_LOAD_NEWTONS, result, "slip " + slip);
      }
      result.set(1.0, 2.0, 3.0, true);
      for (final double bad :
          new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
        for (int argument = 0; argument < 6; argument++) {
          final double[] in = {CORNER_LOAD_NEWTONS, 1.0, 1.0, 1.0, 1.0, SUBSTEP_SECONDS};
          in[argument] = bad;
          assertThrows(
              IllegalArgumentException.class,
              () -> tire.computeContactForce(in[0], in[1], in[2], in[3], in[4], in[5], result));
        }
      }
      assertEquals(1.0, result.longitudinalForceNewtons(), "a refused call must not write");
      assertEquals(2.0, result.lateralForceNewtons(), "a refused call must not write");
      assertEquals(3.0, result.scrubTorqueNm(), "a refused call must not write");
      // A lifted wheel has no traction circle left.
      tire.computeContactForce(0.0, 2.0, -2.0, 1.0, 5.0, SUBSTEP_SECONDS, result);
      assertEquals(0.0, result.longitudinalForceNewtons());
      assertEquals(0.0, result.lateralForceNewtons());
      assertEquals(0.0, result.scrubTorqueNm());
    }
  }

  @Test
  void robotWithSteeringModulesNeverAcceleratesBeyondTireGrip() {
    // Low grip, so that the tires and not the motors set the limit.
    final SwerveWheelPreset wheel = SwerveWheelPreset.COLSON_PERFORMA_WORN;
    final double limit =
        wheel.staticFrictionLongitudinal() * BodyFrameImuModel.STANDARD_GRAVITY_MPS2;
    final double period = 0.02;
    final RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withYassSwerve(wheel, 55.0, 0.58)
            .withDeterministicSeed(2027L)
            .build();
    try (YapsWorld world = YapsWorld.createHeadless(config)) {
      TelemetryPose previous = world.robotPoseBlueOrigin(0);
      double previousDx = 0.0;
      double previousDy = 0.0;
      double peak = 0.0;
      for (int i = 0; i < 300; i++) {
        // All modules turn at 3 rad/s under full voltage, with the two sides toed against each
        // other, and the voltage reverses every half second.
        final double angle = 3.0 * period * i;
        final double toe = 0.3;
        final double volts = (i / 25) % 2 == 0 ? 12.0 : -12.0;
        world.setDriveModuleInputs(
            volts, volts, volts, volts, angle + toe, angle - toe, angle + toe, angle - toe);
        world.stepRobotPeriod();
        final TelemetryPose pose = world.robotPoseBlueOrigin(0);
        final double dx = pose.xMeters() - previous.xMeters();
        final double dy = pose.yMeters() - previous.yMeters();
        final double acceleration =
            Math.hypot(dx - previousDx, dy - previousDy) / (period * period);
        assertTrue(Double.isFinite(acceleration), "period " + i);
        assertTrue(acceleration <= limit + 1e-6, "period " + i + ": " + acceleration + " m/s^2");
        peak = Math.max(peak, acceleration);
        previous = pose;
        previousDx = dx;
        previousDy = dy;
      }
      assertTrue(peak > 0.5 * limit, "The run must load the tires, peak was " + peak);
    }
  }

  private static void assertInsideCircle(
      final double limitNewtons, final TireForceResult result, final String at) {
    final double force =
        Math.hypot(result.longitudinalForceNewtons(), result.lateralForceNewtons());
    // NaN fails this comparison too.
    assertTrue(force <= limitNewtons * (1.0 + 1e-12), at + ": " + force + " > " + limitNewtons);
    assertTrue(Double.isFinite(result.scrubTorqueNm()), at + ": scrub torque");
  }

  // ---------------------------------------------------------------- Powered hopper lane

  @Test
  void rollerGripStartsContinuouslyAtZeroClearance() {
    final double maxSlipForce = ROLLER_MU * ROLLER_STIFFNESS;
    double previousNormal = 0.0;
    for (int tenthsOfMillimeter = -100; tenthsOfMillimeter <= 200; tenthsOfMillimeter++) {
      final double interference = 1e-4 * tenthsOfMillimeter;
      final RollerContactResult contact =
          ROLLER.evaluate(ROLLER_GAP + interference, ROLLER_SPEED_RAD_PER_SEC, 0.0);
      final double normal = contact.normalCompressionForceNewtons();
      final double drive = contact.tangentialDriveForceNewtons();
      assertTrue(Double.isFinite(normal) && Double.isFinite(drive));
      assertEquals(ROLLER_STIFFNESS * Math.max(0.0, interference), normal, 1e-9);
      assertEquals(maxSlipForce * Math.max(0.0, interference), drive, 1e-9);
      assertTrue(normal >= previousNormal, "less clearance must not press less");
      if (tenthsOfMillimeter != 0) {
        assertEquals(interference > 0.0, contact.engaged());
      }
      previousNormal = normal;
    }
    assertFalse(ROLLER.evaluate(ROLLER_GAP, ROLLER_SPEED_RAD_PER_SEC, 0.0).engaged());
    // A piece at roller speed is carried along without force.
    final RollerContactResult synchronous =
        ROLLER.evaluate(
            PIECE_DIAMETER, ROLLER_SPEED_RAD_PER_SEC, ROLLER_SPEED_RAD_PER_SEC * ROLLER_RADIUS);
    assertEquals(0.0, synchronous.tangentialDriveForceNewtons());
    for (final double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(IllegalArgumentException.class, () -> ROLLER.evaluate(bad, 1.0, 1.0));
      assertThrows(IllegalArgumentException.class, () -> ROLLER.evaluate(0.1, bad, 1.0));
      assertThrows(IllegalArgumentException.class, () -> ROLLER.evaluate(0.1, 1.0, bad));
    }
  }

  @Test
  void openLaneFeedsEveryPieceInOrder() {
    final Lane lane = new Lane(filled(5, PIECE_DIAMETER));
    lane.run(2.0, ROLLER_SPEED_RAD_PER_SEC, false);
    assertEquals(5, lane.piecesPastGate());
  }

  @Test
  void blockedLaneHoldsTheRollerForcesWithoutRunawayAndClearsInReverse() {
    final int pieces = 5;
    final Lane lane = new Lane(filled(pieces, PIECE_DIAMETER));
    lane.run(6.0, ROLLER_SPEED_RAD_PER_SEC, true);

    assertEquals(0, lane.piecesPastGate());
    // The rollers slip on the stopped pieces, so each pushes with mu * N and the gate carries all.
    final double traction = ROLLER_MU * ROLLER_STIFFNESS * (PIECE_DIAMETER - ROLLER_GAP);
    assertEquals(pieces * traction, lane.gateForceNewtons, 0.01 * pieces * traction);
    for (final double velocity : lane.velocities) {
      assertEquals(0.0, velocity, 1e-3, "a blocked piece must come to rest");
    }

    lane.run(2.0, -ROLLER_SPEED_RAD_PER_SEC, true);
    assertEquals(0.0, lane.gateForceNewtons, "the gate must not pull on a piece that leaves");
    for (final double position : lane.positions) {
      assertTrue(position < 0.0, "reversing must clear the lane, piece at " + position);
    }
  }

  @Test
  void looseFrontPieceIsPushedOutButLooseTailPieceIsStranded() {
    final double loose = ROLLER_GAP - 0.002;
    final Lane looseFront = new Lane(new double[] {loose, PIECE_DIAMETER, PIECE_DIAMETER});
    looseFront.run(2.0, ROLLER_SPEED_RAD_PER_SEC, false);
    assertEquals(3, looseFront.piecesPastGate());

    final Lane looseTail = new Lane(new double[] {PIECE_DIAMETER, PIECE_DIAMETER, loose});
    final double start = looseTail.positions[2];
    looseTail.run(2.0, ROLLER_SPEED_RAD_PER_SEC, false);
    assertEquals(2, looseTail.piecesPastGate());
    assertEquals(start, looseTail.positions[2], "nothing touches the tail piece");
  }

  private static double[] filled(final int count, final double diameter) {
    final double[] diameters = new double[count];
    Arrays.fill(diameters, diameter);
    return diameters;
  }

  /**
   * One row of pieces under driven rollers, from x = 0 to a gate. Piece 0 is the one nearest the
   * gate. Pieces touch each other and the gate through the Hunt-Crossley model.
   */
  private static final class Lane {

    private static final double STEP_SECONDS = 1e-4;
    private static final double SPACING_METERS = 0.005;

    private final HuntCrossleyContactModel contact =
        new HuntCrossleyContactModel(GamePieceContactPreset.FUEL_SPHERE);
    private final double[] diameters;
    private final double[] positions;
    private final double[] velocities;
    private final double[] forces;
    private final double gatePosition;
    private double gateForceNewtons;

    Lane(final double[] diameters) {
      this.diameters = diameters.clone();
      final int count = diameters.length;
      positions = new double[count];
      velocities = new double[count];
      forces = new double[count];
      double x = 0.05;
      for (int i = count - 1; i >= 0; i--) {
        positions[i] = x + 0.5 * diameters[i];
        x += diameters[i] + SPACING_METERS;
      }
      gatePosition = x + 0.10;
    }

    void run(final double seconds, final double rollerSpeed, final boolean gateClosed) {
      final int steps = (int) Math.round(seconds / STEP_SECONDS);
      for (int step = 0; step < steps; step++) {
        step(rollerSpeed, gateClosed);
      }
    }

    private void step(final double rollerSpeed, final boolean gateClosed) {
      for (int i = 0; i < positions.length; i++) {
        final boolean underRollers = positions[i] >= 0.0 && positions[i] <= gatePosition;
        forces[i] =
            underRollers
                ? ROLLER
                    .evaluate(diameters[i], rollerSpeed, velocities[i])
                    .tangentialDriveForceNewtons()
                : 0.0;
      }
      for (int i = 1; i < positions.length; i++) {
        final double reach = 0.5 * (diameters[i - 1] + diameters[i]);
        final double push =
            push(reach - (positions[i - 1] - positions[i]), velocities[i] - velocities[i - 1]);
        forces[i - 1] += push;
        forces[i] -= push;
      }
      gateForceNewtons =
          gateClosed ? push(positions[0] + 0.5 * diameters[0] - gatePosition, velocities[0]) : 0.0;
      forces[0] -= gateForceNewtons;
      for (int i = 0; i < positions.length; i++) {
        velocities[i] += forces[i] / PIECE_MASS * STEP_SECONDS;
        positions[i] += velocities[i] * STEP_SECONDS;
        assertTrue(Double.isFinite(positions[i]) && Double.isFinite(velocities[i]), "piece " + i);
        // Nothing in the lane can push a piece past the surface speed of the rollers for long.
        assertTrue(
            Math.abs(velocities[i]) < 2.0 * ROLLER_SPEED_RAD_PER_SEC * ROLLER_RADIUS,
            "piece " + i + " at " + velocities[i] + " m/s");
        if (i > 0) {
          assertTrue(
              positions[i - 1] - positions[i] > 0.5 * PIECE_DIAMETER,
              "pieces " + (i - 1) + " and " + i + " ran into each other");
        }
      }
    }

    private double push(final double overlap, final double approachRate) {
      final ContactForce force = contact.computeContactForce(overlap, approachRate, 0.0);
      assertTrue(force.normalForceNewtons() >= 0.0, "contacts must not pull");
      return force.normalForceNewtons();
    }

    int piecesPastGate() {
      int count = 0;
      for (int i = 0; i < positions.length; i++) {
        if (positions[i] - 0.5 * diameters[i] > gatePosition) {
          count++;
        }
      }
      return count;
    }
  }

  // ---------------------------------------------------------------- Gravity chute in MuJoCo

  private static final int CHUTE_PIECES = 5;
  private static final double CHUTE_STEP_SECONDS = 0.002;
  private static final int CHUTE_STEPS = 1_500;
  private static final int STEPS_PER_SECOND = 500;
  private static final double SILL_TOP_METERS = 2.0;

  @ParameterizedTest
  @ValueSource(doubles = {1.02, 1.10, 1.50})
  void liveMujocoChuteWiderThanAPieceDrainsCompletely(final double openingInDiameters) {
    final List<RigidBodySnapshot> pieces =
        dropThroughChute(openingInDiameters, openingInDiameters).pieces();
    for (int i = 0; i < CHUTE_PIECES; i++) {
      final double z = pieces.get(i).positionZMeters();
      assertTrue(z < SILL_TOP_METERS - 1.0, "piece " + i + " stuck at z = " + z);
    }
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.90, 0.95})
  void liveMujocoChuteNarrowerThanAPieceHoldsTheWholeStackInPlace(final double openingInDiameters) {
    final ChuteRun run = dropThroughChute(1.10, openingInDiameters);
    final List<RigidBodySnapshot> pieces = run.pieces();
    // The top piece carries no load and keeps jittering at about 0.01 m/s, so this checks where
    // the pieces are and not how fast. They stay within 0.1 mm.
    assertEquals(0.0, run.finalSecondTravelMeters(), 5e-4, "the jammed stack must not creep");
    // A sphere on the edges of a square hole sits this far above them.
    final double seat = 0.5 * PIECE_DIAMETER * Math.sqrt(1.0 - Math.pow(openingInDiameters, 2.0));
    assertEquals(SILL_TOP_METERS + seat, pieces.get(0).positionZMeters(), 0.01);
    for (int i = 0; i < CHUTE_PIECES; i++) {
      if (i > 0) {
        final double rise = pieces.get(i).positionZMeters() - pieces.get(i - 1).positionZMeters();
        assertTrue(rise > 0.9 * PIECE_DIAMETER, "piece " + i + " sank into the one below");
      }
    }
  }

  /**
   * End of a chute run.
   *
   * @param pieces last state of each piece, the lowest first
   * @param finalSecondTravelMeters farthest any piece got from where it was one second before the
   *     end
   */
  private record ChuteRun(List<RigidBodySnapshot> pieces, double finalSecondTravelMeters) {}

  /** Drops a column of pieces down a square shaft onto a sill with a square opening. */
  private static ChuteRun dropThroughChute(
      final double shaftInDiameters, final double openingInDiameters) {
    final double shaft = shaftInDiameters * PIECE_DIAMETER;
    final double opening = openingInDiameters * PIECE_DIAMETER;
    final StringBuilder mjcf =
        new StringBuilder("<mujoco model=\"chute\"><option cone=\"pyramidal\"/><worldbody>");
    appendSquareTube(mjcf, 0.5 * shaft, SILL_TOP_METERS + 0.75, 0.75);
    appendSquareTube(mjcf, 0.5 * opening, SILL_TOP_METERS - 0.02, 0.02);
    for (int i = 0; i < CHUTE_PIECES; i++) {
      // Off center, to alternating sides, so that the pieces do touch the walls and each other.
      final double offset = (i % 2 == 0 ? 0.2 : -0.2) * (shaft - PIECE_DIAMETER);
      mjcf.append(
          String.format(
              Locale.ROOT,
              """
              <body name="piece%d" pos="%.6f %.6f %.6f"><freejoint/>
                <geom type="sphere" size="%.6f" mass="%.6f" condim="3" %s/></body>
              """,
              i,
              offset,
              -0.5 * offset,
              SILL_TOP_METERS + (0.6 + 1.02 * i) * PIECE_DIAMETER,
              0.5 * PIECE_DIAMETER,
              PIECE_MASS,
              SurfaceMaterial.FUEL_FOAM.contactAttributes()));
    }
    mjcf.append("</worldbody></mujoco>");

    final RigidBodySnapshot[] pieces = new RigidBodySnapshot[CHUTE_PIECES];
    final RigidBodySnapshot[] reference = new RigidBodySnapshot[CHUTE_PIECES];
    double travel = 0.0;
    final PhysicsKernelConfig config =
        new PhysicsKernelConfig().withSubstepSeconds(CHUTE_STEP_SECONDS);
    try (NativePhysicsBridge bridge =
        NativePhysicsBridge.open(NativeLibraryTestSupport.requireMujoco(), config)) {
      bridge.loadMjcf(mjcf.toString());
      for (int step = 0; step < CHUTE_STEPS; step++) {
        bridge.step(CHUTE_STEP_SECONDS);
        for (int i = 0; i < CHUTE_PIECES; i++) {
          pieces[i] = bridge.readBodySnapshot(i);
          final double height = pieces[i].positionZMeters();
          if (step <= CHUTE_STEPS - STEPS_PER_SECOND) {
            reference[i] = pieces[i];
          } else {
            travel = Math.max(travel, distance(reference[i], pieces[i]));
          }
          assertTrue(Double.isFinite(speed(pieces[i])) && Double.isFinite(height), "piece " + i);
          // Inside the shaft a piece stays between the walls, give or take contact softness.
          if (height > SILL_TOP_METERS + 0.5 * PIECE_DIAMETER) {
            final double play = 0.5 * (shaft - PIECE_DIAMETER) + 0.005;
            assertEquals(0.0, pieces[i].positionXMeters(), play, "x of piece " + i);
            assertEquals(0.0, pieces[i].positionYMeters(), play, "y of piece " + i);
          }
        }
      }
      assertEquals(0, bridge.contactBufferFullWarnings());
      assertEquals(0, bridge.constraintBufferFullWarnings());
    }
    return new ChuteRun(List.of(pieces), travel);
  }

  private static void appendSquareTube(
      final StringBuilder mjcf,
      final double innerHalfWidth,
      final double centerZ,
      final double halfHeight) {
    final double halfWall = 0.05;
    final double center = innerHalfWidth + halfWall;
    final double length = innerHalfWidth + 2.0 * halfWall;
    for (final int side : new int[] {-1, 1}) {
      mjcf.append(
          String.format(
              Locale.ROOT,
              """
              <geom type="box" pos="%.6f 0 %.6f" size="%.6f %.6f %.6f" %s/>
              <geom type="box" pos="0 %.6f %.6f" size="%.6f %.6f %.6f" %s/>
              """,
              side * center,
              centerZ,
              halfWall,
              length,
              halfHeight,
              SurfaceMaterial.POLYCARBONATE.contactAttributes(),
              side * center,
              centerZ,
              length,
              halfWall,
              halfHeight,
              SurfaceMaterial.POLYCARBONATE.contactAttributes()));
    }
  }

  private static double distance(final RigidBodySnapshot from, final RigidBodySnapshot to) {
    return Math.hypot(
        Math.hypot(
            to.positionXMeters() - from.positionXMeters(),
            to.positionYMeters() - from.positionYMeters()),
        to.positionZMeters() - from.positionZMeters());
  }

  private static double speed(final RigidBodySnapshot piece) {
    return Math.hypot(
        Math.hypot(piece.linearVelocityXMps(), piece.linearVelocityYMps()),
        piece.linearVelocityZMps());
  }
}
