// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import yaps.core.gamepiece.RollerTransitKinematics.FeedRegime;
import yaps.core.gamepiece.RollerTransitKinematics.Roller;
import yaps.core.gamepiece.RollerTransitKinematics.StepResult;

/** Roller feed, soft-roller creep, anti-overlap and energy bounds of a single-file chute. */
final class RollerTransitKinematicsTest {

  /** About one FUEL ball: 0.215 kg and 15 cm across. */
  private static final double MASS = 0.215;

  private static final double SPACING = 0.15;
  private static final double RADIUS = 0.0254;
  private static final double NIP = 0.03;
  private static final double TRACTION = 20.0;
  private static final double CREEP =
      RollerTransitKinematics.SOFT_ROLLER_CREEP_LIMIT_METERS_PER_SECOND;
  private static final double STEP = 0.02;
  private static final double EPS = 1.0e-12;

  private static RollerTransitKinematics chute(final double frictionDeceleration) {
    return new RollerTransitKinematics(MASS, SPACING, frictionDeceleration, 32);
  }

  private static Roller roller(final double position, final double omega) {
    return new Roller(position, NIP, RADIUS, omega, TRACTION, Double.POSITIVE_INFINITY, false);
  }

  private static Roller stalledRoller(final double position, final double omega) {
    return new Roller(position, NIP, RADIUS, omega, TRACTION, Double.POSITIVE_INFINITY, true);
  }

  private static double sum(final double[] values) {
    double total = 0.0;
    for (double value : values) {
      total += value;
    }
    return total;
  }

  private static void assertSpacedAndOrdered(final double[] positions) {
    for (int i = 1; i < positions.length; i++) {
      double gap = positions[i] - positions[i - 1];
      assertTrue(gap >= SPACING - 1.0e-9, "gap " + i + " = " + gap);
    }
  }

  // ---------------------------------------------------------------- feed velocity and creep clamp

  @Test
  void tangentialFeedVelocityIsShaftSpeedTimesRadius() {
    assertEquals(2.54, RollerTransitKinematics.tangentialFeedVelocity(100.0, RADIUS), EPS);
    assertEquals(-2.54, RollerTransitKinematics.tangentialFeedVelocity(-100.0, RADIUS), EPS);
    assertEquals(0.0, RollerTransitKinematics.tangentialFeedVelocity(0.0, RADIUS), 0.0);
    assertEquals(2.54, roller(0.0, 100.0).surfaceSpeedMetersPerSecond(), EPS);
    assertThrows(
        IllegalArgumentException.class,
        () -> RollerTransitKinematics.tangentialFeedVelocity(Double.NaN, RADIUS));
    assertThrows(
        IllegalArgumentException.class,
        () -> RollerTransitKinematics.tangentialFeedVelocity(10.0, 0.0));
  }

  @Test
  void creepClampLimitsSpeedsToEightCentimetersPerSecond() {
    assertEquals(0.08, CREEP, 0.0);
    assertEquals(0.08, RollerTransitKinematics.clampToCreep(3.0), 0.0);
    assertEquals(-0.08, RollerTransitKinematics.clampToCreep(-3.0), 0.0);
    assertEquals(0.05, RollerTransitKinematics.clampToCreep(0.05), 0.0);
    assertEquals(-0.02, RollerTransitKinematics.clampToCreep(-0.02), 0.0);
  }

  @Test
  void regimeIsDriveAboveCreepHoldWithinItAndStallWhenFlagged() {
    Roller unitRadius = new Roller(0.0, NIP, 1.0, 0.08, TRACTION, Double.POSITIVE_INFINITY, false);
    assertEquals(FeedRegime.HOLD, unitRadius.regime(), "exactly at the creep limit holds");
    Roller justAbove =
        new Roller(0.0, NIP, 1.0, 0.0800001, TRACTION, Double.POSITIVE_INFINITY, false);
    assertEquals(FeedRegime.DRIVE, justAbove.regime());
    assertEquals(FeedRegime.HOLD, roller(0.0, 0.0).regime());
    assertEquals(FeedRegime.HOLD, roller(0.0, -3.0).regime(), "-0.0762 m/s is within creep");
    assertEquals(FeedRegime.DRIVE, roller(0.0, -100.0).regime());
    assertEquals(FeedRegime.STALL, stalledRoller(0.0, 100.0).regime());
    assertEquals(0.0, stalledRoller(0.0, 100.0).targetSpeedMetersPerSecond(), 0.0);
  }

  // ----------------------------------------------------------------------------- roller traction

  @ParameterizedTest
  @ValueSource(doubles = {0.0005, 0.001, 0.02, 0.5, 5.0})
  void drivingRollerNeverOvershootsItsSurfaceSpeedForAnyStep(final double stepSeconds) {
    RollerTransitKinematics chute = chute(0.0);
    double surface = 100.0 * RADIUS;
    double[] positions = {1.0};
    double[] velocities = {0.0};

    chute.step(positions, velocities, List.of(roller(1.0, 100.0)), stepSeconds);

    double expected = Math.min(surface, TRACTION / MASS * stepSeconds);
    assertEquals(expected, velocities[0], EPS);
    assertTrue(velocities[0] <= surface);
    assertEquals(1.0 + velocities[0] * stepSeconds, positions[0], EPS);
  }

  @Test
  void drivingRollerConvergesMonotonicallyToItsSurfaceSpeed() {
    RollerTransitKinematics chute = chute(0.0);
    Roller wide = new Roller(0.0, 100.0, RADIUS, 100.0, 2.0, Double.POSITIVE_INFINITY, false);
    double surface = wide.surfaceSpeedMetersPerSecond();
    double[] positions = {0.0};
    double[] velocities = {-1.0};
    double previous = velocities[0];
    for (int i = 0; i < 200; i++) {
      chute.step(positions, velocities, List.of(wide), STEP);
      assertTrue(velocities[0] >= previous, "step " + i);
      assertTrue(velocities[0] <= surface + EPS, "step " + i);
      previous = velocities[0];
    }
    assertEquals(surface, velocities[0], EPS);
  }

  @Test
  void piecesOutsideEveryNipSlowDownOnChuteFrictionWithoutReversing() {
    RollerTransitKinematics chute = chute(2.0);
    double[] positions = {0.0, 1.0};
    double[] velocities = {1.0, -0.03};
    chute.step(positions, velocities, List.of(roller(5.0, 100.0)), STEP);
    assertEquals(1.0 - 2.0 * STEP, velocities[0], EPS);
    assertEquals(0.0, velocities[1], 0.0, "friction stops a slow piece instead of reversing it");
  }

  // ----------------------------------------------------------------------- soft-roller creep

  @ParameterizedTest
  @ValueSource(doubles = {3.0, -2.0, -5.0})
  void stalledRollerClampsAFastPieceInItsNipToCreepSpeed(final double incomingSpeed) {
    RollerTransitKinematics chute = chute(0.0);
    double[] positions = {1.0};
    double[] velocities = {incomingSpeed};

    StepResult result = chute.step(positions, velocities, List.of(stalledRoller(1.0, 150.0)), STEP);

    assertEquals(Math.copySign(CREEP, incomingSpeed), velocities[0], EPS);
    assertTrue(Math.abs(positions[0] - 1.0) <= CREEP * STEP + EPS);
    assertEquals(1, result.creepHeldPieceCount());
    assertTrue(result.dissipatedJoules() > 0.0);
  }

  @Test
  void holdingRollerFeedsTowardItsSlowSurfaceAndNeverPastCreep() {
    RollerTransitKinematics chute = chute(0.0);
    Roller slowWide = new Roller(0.0, 100.0, RADIUS, 2.0, 0.5, Double.POSITIVE_INFINITY, false);
    assertEquals(FeedRegime.HOLD, slowWide.regime());
    double[] positions = {0.0};
    double[] velocities = {0.0};
    for (int i = 0; i < 20; i++) {
      chute.step(positions, velocities, List.of(slowWide), STEP);
      assertTrue(Math.abs(velocities[0]) <= CREEP);
    }
    assertEquals(slowWide.surfaceSpeedMetersPerSecond(), velocities[0], EPS);

    velocities[0] = 1.5;
    chute.step(positions, velocities, List.of(slowWide), STEP);
    assertEquals(CREEP, velocities[0], EPS, "a shoved piece only creeps through a held nip");
  }

  @Test
  void trainPushedIntoHeldRollerStopsBehindItWithoutOverlap() {
    RollerTransitKinematics chute = chute(0.0);
    List<Roller> held = List.of(roller(1.0, 0.0));
    double[] positions = {0.55, 0.70, 0.85, 1.0};
    double[] velocities = {2.0, 2.0, 2.0, 0.0};

    for (int i = 0; i < 10; i++) {
      double heldBefore = positions[3];
      StepResult result = chute.step(positions, velocities, held, STEP);

      assertSpacedAndOrdered(positions);
      assertTrue(Math.abs(positions[3] - heldBefore) <= CREEP * STEP + EPS, "step " + i);
      assertEquals(1, result.creepHeldPieceCount());
      assertEquals(3, result.touchingPairCount(), "the whole train rests against the held piece");
      for (double velocity : velocities) {
        assertTrue(Math.abs(velocity) <= CREEP + EPS, "step " + i + " speed " + velocity);
      }
    }
    assertEquals(1.0, positions[3], CREEP * STEP * 10 + EPS);
  }

  // ------------------------------------------------------------------------------ anti-overlap

  @Test
  void freeCollisionIsInelasticAndConservesMomentum() {
    RollerTransitKinematics chute = chute(0.0);
    double[] positions = {0.0, 0.2};
    double[] velocities = {3.0, 0.0};
    double momentum = MASS * sum(velocities);
    double energy = chute.kineticEnergyJoules(velocities);

    for (int i = 0; i < 10; i++) {
      StepResult result = chute.step(positions, velocities, List.of(), STEP);
      assertSpacedAndOrdered(positions);
      assertEquals(momentum, MASS * sum(velocities), EPS, "step " + i);
      assertTrue(result.kineticEnergyAfterJoules() <= energy + EPS, "step " + i);
      assertEquals(0.0, result.rollerEnergyInputJoules(), 0.0);
      energy = result.kineticEnergyAfterJoules();
    }
    assertEquals(1.5, velocities[0], EPS);
    assertEquals(1.5, velocities[1], EPS);
    assertEquals(SPACING, positions[1] - positions[0], 1.0e-12);
    assertEquals(0.5 * chute.kineticEnergyJoules(new double[] {3.0}), energy, 1.0e-12);
  }

  @Test
  void separatingNeighborsKeepTheirOwnSpeeds() {
    RollerTransitKinematics chute = chute(0.0);
    double[] positions = {0.0, SPACING};
    double[] velocities = {0.5, 1.0};
    chute.step(positions, velocities, List.of(), STEP);
    assertEquals(0.5, velocities[0], 0.0);
    assertEquals(1.0, velocities[1], 0.0);
  }

  @Test
  void overlappingSpawnIsPushedApartWithoutAddingSpeed() {
    RollerTransitKinematics chute = chute(0.0);
    double[] positions = {0.0, 0.05, 0.10, 0.10};
    double[] velocities = new double[4];
    double centroid = sum(positions) / positions.length;

    StepResult result = chute.step(positions, velocities, List.of(), STEP);

    assertSpacedAndOrdered(positions);
    assertEquals(centroid, sum(positions) / positions.length, EPS, "equal masses keep centroid");
    assertArrayEquals(new double[4], velocities, 0.0);
    assertEquals(0.0, result.kineticEnergyAfterJoules(), 0.0);
    assertEquals(3, result.touchingPairCount());
  }

  @Test
  void drivingRollerFeedsTrainAtItsSurfaceSpeedWithoutOverlap() {
    RollerTransitKinematics chute = chute(1.0);
    Roller feeder = new Roller(0.0, 0.5, RADIUS, 60.0, TRACTION, Double.POSITIVE_INFINITY, false);
    double surface = feeder.surfaceSpeedMetersPerSecond();
    double[] positions = {-0.3, -0.15, 0.0, 0.15, 0.3};
    double[] velocities = new double[5];
    for (int i = 0; i < 5; i++) {
      chute.step(positions, velocities, List.of(feeder), STEP);
      assertSpacedAndOrdered(positions);
      for (double velocity : velocities) {
        assertTrue(velocity <= surface + EPS);
      }
    }
    assertEquals(surface, velocities[2], EPS);
  }

  // ------------------------------------------------------------------------ energy transfer

  @ParameterizedTest
  @ValueSource(doubles = {0.001, 0.005, 0.02, 0.1})
  void rollerEnergyInputStaysWithinTractionWorkPerStep(final double stepSeconds) {
    RollerTransitKinematics chute = chute(0.0);
    Roller feeder = roller(1.0, 160.0);
    double[] positions = {1.0};
    double[] velocities = {0.5};

    StepResult result = chute.step(positions, velocities, List.of(feeder), stepSeconds);

    double tractionWork = TRACTION * feeder.surfaceSpeedMetersPerSecond() * stepSeconds;
    assertEquals(tractionWork, result.rollerEnergyBudgetJoules(), EPS);
    assertTrue(result.rollerEnergyInputJoules() > 0.0);
    assertTrue(result.rollerEnergyInputJoules() <= tractionWork + EPS);
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.005, 0.02, 0.05})
  void powerCapScalesTractionSoEnergyGainEqualsPowerTimesStep(final double stepSeconds) {
    RollerTransitKinematics chute = chute(0.0);
    double power = 5.0;
    Roller capped = new Roller(1.0, NIP, RADIUS, 160.0, 200.0, power, false);
    double[] positions = {1.0};
    double[] velocities = {0.0};

    StepResult result = chute.step(positions, velocities, List.of(capped), stepSeconds);

    assertEquals(power * stepSeconds, result.rollerEnergyBudgetJoules(), EPS);
    assertEquals(power * stepSeconds, result.rollerEnergyInputJoules(), 1.0e-12);
    assertEquals(Math.sqrt(2.0 * power * stepSeconds / MASS), velocities[0], 1.0e-9);
  }

  @Test
  void powerCapIsSharedByEveryPieceInTheNipAndBrakingIsNotLimited() {
    RollerTransitKinematics chute = new RollerTransitKinematics(MASS, 0.01, 0.0, 4);
    Roller capped = new Roller(0.0, 0.05, RADIUS, 160.0, 200.0, 2.0, false);
    double[] positions = {-0.02, 0.0, 0.02};
    double[] velocities = {0.0, 0.0, 0.0};
    StepResult pushed = chute.step(positions, velocities, List.of(capped), STEP);
    assertEquals(2.0 * STEP, pushed.rollerEnergyInputJoules(), 1.0e-12);

    Roller zeroPower = new Roller(0.0, 0.05, RADIUS, 0.0, 200.0, 0.0, false);
    double[] fast = {0.0};
    double[] fastVelocity = {3.0};
    StepResult braked = chute.step(fast, fastVelocity, List.of(zeroPower), STEP);
    assertTrue(braked.rollerEnergyInputJoules() < 0.0, "braking removes energy despite 0 W");
    assertTrue(Math.abs(fastVelocity[0]) <= CREEP);

    double[] still = {0.0};
    double[] stillVelocity = {0.0};
    Roller zeroPowerDrive = new Roller(0.0, 0.05, RADIUS, 160.0, 200.0, 0.0, false);
    StepResult none = chute.step(still, stillVelocity, List.of(zeroPowerDrive), STEP);
    assertEquals(0.0, none.rollerEnergyInputJoules(), 0.0);
    assertEquals(0.0, stillVelocity[0], 0.0, "a 0 W roller cannot start a resting piece");
  }

  // --------------------------------------------------------------- randomized invariants

  /** Returns the final positions followed by the final velocities. */
  private static double[] randomizedRun(final long seed, final int steps, final boolean check) {
    RollerTransitKinematics chute = chute(1.5);
    Random random = new Random(seed);
    int count = 12;
    double[] positions = new double[count];
    double[] velocities = new double[count];
    for (int i = 0; i < count; i++) {
      positions[i] = i * (SPACING + 0.02 * random.nextDouble());
      velocities[i] = random.nextDouble() * 2.0 - 1.0;
    }
    double[] rollerPositions = {0.5, 1.2, 2.0};
    List<Roller> rollers = new ArrayList<>(3);
    boolean[] heldAtStart = new boolean[count];

    for (int step = 0; step < steps; step++) {
      rollers.clear();
      for (double rollerPosition : rollerPositions) {
        double omega = random.nextInt(4) == 0 ? 0.0 : random.nextDouble() * 300.0 - 150.0;
        double power = random.nextBoolean() ? Double.POSITIVE_INFINITY : 1.0 + random.nextDouble();
        boolean stalled = random.nextInt(6) == 0;
        rollers.add(new Roller(rollerPosition, 0.05, RADIUS, omega, TRACTION, power, stalled));
      }
      double stepSeconds = 0.001 + 0.049 * random.nextDouble();
      for (int i = 0; i < count; i++) {
        heldAtStart[i] = false;
        for (Roller roller : rollers) {
          if (Math.abs(positions[i] - roller.positionMeters()) <= roller.nipHalfWidthMeters()) {
            heldAtStart[i] = roller.regime() != FeedRegime.DRIVE;
          }
        }
      }

      StepResult result = chute.step(positions, velocities, rollers, stepSeconds);

      if (!check) {
        continue;
      }
      assertSpacedAndOrdered(positions);
      for (int i = 0; i < count; i++) {
        assertTrue(Double.isFinite(positions[i]) && Double.isFinite(velocities[i]));
        if (heldAtStart[i]) {
          assertTrue(Math.abs(velocities[i]) <= CREEP + EPS, "held piece " + i + " at " + step);
        }
      }
      assertTrue(
          result.rollerEnergyInputJoules() <= result.rollerEnergyBudgetJoules() + 1.0e-9,
          "input beyond budget at step " + step);
      assertTrue(
          result.kineticEnergyAfterJoules()
              <= result.kineticEnergyBeforeJoules() + result.rollerEnergyInputJoules() + 1.0e-9,
          "energy created at step " + step);
      assertTrue(result.dissipatedJoules() >= -1.0e-9, "negative dissipation at step " + step);
    }
    double[] state = new double[2 * count];
    System.arraycopy(positions, 0, state, 0, count);
    System.arraycopy(velocities, 0, state, count, count);
    return state;
  }

  @Test
  void randomizedChuteKeepsSpacingCreepAndEnergyBounds() {
    randomizedRun(20_270_101L, 5_000, true);
  }

  @Test
  void identicalInputsGiveBitIdenticalTrajectories() {
    double[] first = randomizedRun(42L, 2_000, false);
    double[] second = randomizedRun(42L, 2_000, false);
    assertArrayEquals(first, second, 0.0);
  }

  // ------------------------------------------------------------------------------ validation

  @Test
  void rejectsInvalidChuteAndRollerParameters() {
    assertThrows(IllegalArgumentException.class, () -> new RollerTransitKinematics(0, 0.1, 0, 1));
    assertThrows(IllegalArgumentException.class, () -> new RollerTransitKinematics(MASS, 0, 0, 1));
    assertThrows(
        IllegalArgumentException.class, () -> new RollerTransitKinematics(MASS, 0.1, -1, 1));
    assertThrows(
        IllegalArgumentException.class, () -> new RollerTransitKinematics(MASS, 0.1, 0, 0));
    assertThrows(
        IllegalArgumentException.class,
        () -> new Roller(Double.NaN, NIP, RADIUS, 0, TRACTION, 1, false));
    assertThrows(
        IllegalArgumentException.class, () -> new Roller(0, 0, RADIUS, 0, TRACTION, 1, false));
    assertThrows(IllegalArgumentException.class, () -> new Roller(0, NIP, RADIUS, 0, -1, 1, false));
    assertThrows(
        IllegalArgumentException.class,
        () -> new Roller(0, NIP, RADIUS, 0, TRACTION, Double.NaN, false));
    assertThrows(
        IllegalArgumentException.class, () -> new Roller(0, NIP, RADIUS, 0, TRACTION, -1, false));
  }

  @Test
  void rejectsInvalidStepInputs() {
    RollerTransitKinematics chute = new RollerTransitKinematics(MASS, SPACING, 0.0, 2);
    List<Roller> none = List.of();
    assertThrows(
        IllegalArgumentException.class,
        () -> chute.step(new double[] {0}, new double[] {0}, none, Double.NaN));
    assertThrows(
        IllegalArgumentException.class,
        () -> chute.step(new double[] {0}, new double[] {0}, none, 0.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> chute.step(new double[] {0, 1}, new double[] {0}, none, STEP));
    assertThrows(
        IllegalArgumentException.class,
        () -> chute.step(new double[] {1, 0}, new double[] {0, 0}, none, STEP));
    assertThrows(
        IllegalArgumentException.class,
        () -> chute.step(new double[] {0, 1, 2}, new double[] {0, 0, 0}, none, STEP));
    assertThrows(
        IllegalArgumentException.class,
        () -> chute.step(new double[] {0}, new double[] {Double.POSITIVE_INFINITY}, none, STEP));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            chute.step(
                new double[] {0},
                new double[] {0},
                List.of(roller(0.0, 10.0), roller(0.05, 10.0)),
                STEP));
  }
}
