// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

import java.util.List;

/**
 * One-dimensional transit kinematics for identical game pieces in a single-file chute, such as an
 * intake-to-hopper indexer or a feeder into a shooter.
 *
 * <p>This is an internal helper. It is package-private, no {@code SimWorld} code calls it, and it
 * never touches the native MuJoCo bridge. Each piece is a point on the chute centerline, at a path
 * coordinate {@code s} in meters that grows downstream, with a speed along the chute in meters per
 * second. The caller owns the two arrays and {@link #step} updates them in place.
 *
 * <h2>Model</h2>
 *
 * <ol>
 *   <li><b>Roller feed.</b> A {@link Roller} touches every piece whose center is within its nip
 *       half-width at the start of the step. Its tangential surface speed is {@code omega * r}, see
 *       {@link #tangentialFeedVelocity}. Traction drives a piece toward that speed, but the change
 *       in one step is at most {@code tractionLimit / mass * dt}, so a piece never overshoots the
 *       surface speed, however long the step.
 *   <li><b>Soft-roller creep clamp.</b> A stalled roller, or one whose surface speed is within
 *       {@link #SOFT_ROLLER_CREEP_LIMIT_METERS_PER_SECOND} (a hold), grips its pieces but lets the
 *       foam creep a little. Pieces in its nip end every step no faster than 0.08 m/s in either
 *       direction. See {@link FeedRegime}.
 *   <li><b>Chute friction.</b> Pieces outside every nip slow down at a constant rate, and never
 *       reverse because of it.
 *   <li><b>Anti-overlap.</b> Centers of neighboring pieces stay at least {@code minimumSpacing}
 *       apart. The predicted positions are projected onto that constraint with a pool-adjacent
 *       violators pass, which is the exact mass-weighted least-squares correction. Pieces held in a
 *       creep nip act as if infinitely heavy, so a train pushed into a held roller stops behind it
 *       instead of shoving it. Touching pieces that approach each other then share one speed: the
 *       momentum-weighted mean, clamped to the creep band if the group contains a held piece. That
 *       is a perfectly inelastic collision.
 *   <li><b>Bounded energy transfer.</b> Only the roller feed stage can add kinetic energy. For one
 *       roller it adds at most {@code tractionLimit * |surfaceSpeed| * dt} per piece, and at most
 *       {@code maxPower * dt} over all of its pieces: the traction impulses are scaled down when
 *       the power budget would be exceeded. Creep clamping, chute friction and collisions only
 *       remove energy, so over one step {@code KE_after <= KE_before + rollerEnergyInput <=
 *       KE_before + rollerEnergyBudget}.
 * </ol>
 *
 * <p>The traction limit of a roller is the Coulomb bound {@code mu * N}. {@link
 * CompliantIntakeRollerModel#evaluate} gives {@code N} for a given squeeze if you want to derive
 * it.
 *
 * <p>The update is deterministic: no randomness, no clocks, and a fixed order of floating point
 * operations. After construction, {@link #step} only allocates its result record.
 *
 * <p>Instances are not thread-safe, because they reuse scratch arrays.
 */
final class RollerTransitKinematics {

  /** Fastest a piece may move through the nip of a stalled or holding soft roller, in m/s. */
  static final double SOFT_ROLLER_CREEP_LIMIT_METERS_PER_SECOND = 0.08;

  /** How a roller treats the pieces in its nip during one step. */
  enum FeedRegime {
    /** Surface speed above the creep limit: traction drives pieces, with no speed clamp. */
    DRIVE,
    /** Surface speed within the creep limit: traction toward that speed, then the creep clamp. */
    HOLD,
    /** The shaft is stalled: the surface is treated as stopped, then the creep clamp applies. */
    STALL
  }

  /**
   * One feed roller along the chute, for one step. Create a new one when its speed changes.
   *
   * @param positionMeters path coordinate of the roller contact line along the chute, in meters
   * @param nipHalfWidthMeters how far from the contact line a piece center still touches, in meters
   * @param radiusMeters outer radius of the roller, in meters
   * @param angularVelocityRadPerSec shaft speed; positive feeds pieces downstream, in rad/s
   * @param tractionLimitNewtons largest tangential force on one piece, {@code mu * N}, in newtons
   * @param maxPowerWatts largest rate of kinetic energy given to all nip pieces, in watts; use
   *     {@link Double#POSITIVE_INFINITY} for no limit
   * @param stalled whether the shaft is stalled, for example because a motor model reports that its
   *     current limit holds it, in which case the surface is treated as stopped
   */
  record Roller(
      double positionMeters,
      double nipHalfWidthMeters,
      double radiusMeters,
      double angularVelocityRadPerSec,
      double tractionLimitNewtons,
      double maxPowerWatts,
      boolean stalled) {

    /** Rejects non-finite or out-of-range roller parameters. */
    Roller {
      requireFinite(positionMeters, "positionMeters");
      requirePositiveFinite(nipHalfWidthMeters, "nipHalfWidthMeters");
      requirePositiveFinite(radiusMeters, "radiusMeters");
      requireFinite(angularVelocityRadPerSec, "angularVelocityRadPerSec");
      requireNonNegativeFinite(tractionLimitNewtons, "tractionLimitNewtons");
      if (Double.isNaN(maxPowerWatts) || maxPowerWatts < 0.0) {
        throw new IllegalArgumentException("maxPowerWatts must be >= 0 or positive infinity");
      }
    }

    /**
     * Returns the tangential speed of the roller surface, {@code omega * r}.
     *
     * @return surface speed along the chute in m/s; positive is downstream
     */
    double surfaceSpeedMetersPerSecond() {
      return tangentialFeedVelocity(angularVelocityRadPerSec, radiusMeters);
    }

    /**
     * Returns how this roller treats its nip pieces in this step.
     *
     * @return {@link FeedRegime#STALL} when stalled, {@link FeedRegime#HOLD} when the surface speed
     *     is within the creep limit, and {@link FeedRegime#DRIVE} otherwise
     */
    FeedRegime regime() {
      if (stalled) {
        return FeedRegime.STALL;
      }
      return Math.abs(surfaceSpeedMetersPerSecond()) <= SOFT_ROLLER_CREEP_LIMIT_METERS_PER_SECOND
          ? FeedRegime.HOLD
          : FeedRegime.DRIVE;
    }

    /**
     * Returns the speed that traction pulls nip pieces toward.
     *
     * @return zero when stalled, otherwise the surface speed, in m/s
     */
    double targetSpeedMetersPerSecond() {
      return stalled ? 0.0 : surfaceSpeedMetersPerSecond();
    }

    private boolean contains(final double pieceCenterMeters) {
      return Math.abs(pieceCenterMeters - positionMeters) <= nipHalfWidthMeters;
    }
  }

  /**
   * Energy bookkeeping and contact summary of one {@link #step}.
   *
   * @param kineticEnergyBeforeJoules total kinetic energy of all pieces before the step
   * @param kineticEnergyAfterJoules total kinetic energy of all pieces after the step
   * @param rollerEnergyInputJoules net kinetic energy that roller traction added; negative when the
   *     rollers braked the pieces more than they pushed them
   * @param rollerEnergyBudgetJoules upper bound on the energy the rollers could add in this step:
   *     the sum over rollers of the smaller of {@code maxPower * dt} and {@code tractionLimit *
   *     |surfaceSpeed| * dt * piecesInNip}
   * @param dissipatedJoules energy removed by creep clamping, chute friction and collisions, which
   *     is never negative beyond rounding
   * @param touchingPairCount neighboring pairs that ended the step exactly at minimum spacing
   * @param creepHeldPieceCount pieces that were in the nip of a holding or stalled roller
   */
  record StepResult(
      double kineticEnergyBeforeJoules,
      double kineticEnergyAfterJoules,
      double rollerEnergyInputJoules,
      double rollerEnergyBudgetJoules,
      double dissipatedJoules,
      int touchingPairCount,
      int creepHeldPieceCount) {}

  /** Relative slack when deciding whether two projected neighbors touch. */
  private static final double TOUCH_TOLERANCE = 1.0e-9;

  private final double pieceMassKilograms;
  private final double minimumSpacingMeters;
  private final double chuteDecelerationMetersPerSecondSquared;
  private final int capacity;

  // Scratch arrays, reused by every step so the inner loop does not allocate.
  private final int[] nipRollerIndex;
  private final double[] driveDeltaVelocity;
  private final double[] offsetPositions;
  private final int[] blockStart;
  private final double[] blockWeight;
  private final double[] blockWeightedSum;
  private final int[] blockPinnedCount;
  private final double[] blockPinnedSum;

  // Energy accumulators of the step in progress.
  private double stepRollerInputJoules;
  private double stepRollerBudgetJoules;

  /**
   * Creates the kinematics of one chute.
   *
   * @param pieceMassKilograms mass of one game piece, in kilograms
   * @param minimumSpacingMeters smallest allowed distance between neighboring piece centers, which
   *     is usually the piece diameter, in meters
   * @param chuteDecelerationMetersPerSecondSquared how fast a piece outside every nip slows down on
   *     the chute walls, in m/s^2; zero for a frictionless chute
   * @param capacity most pieces the chute will ever hold, which sizes the scratch arrays
   */
  RollerTransitKinematics(
      final double pieceMassKilograms,
      final double minimumSpacingMeters,
      final double chuteDecelerationMetersPerSecondSquared,
      final int capacity) {
    requirePositiveFinite(pieceMassKilograms, "pieceMassKilograms");
    requirePositiveFinite(minimumSpacingMeters, "minimumSpacingMeters");
    requireNonNegativeFinite(
        chuteDecelerationMetersPerSecondSquared, "chuteDecelerationMetersPerSecondSquared");
    if (capacity <= 0) {
      throw new IllegalArgumentException("capacity must be > 0");
    }
    this.pieceMassKilograms = pieceMassKilograms;
    this.minimumSpacingMeters = minimumSpacingMeters;
    this.chuteDecelerationMetersPerSecondSquared = chuteDecelerationMetersPerSecondSquared;
    this.capacity = capacity;
    this.nipRollerIndex = new int[capacity];
    this.driveDeltaVelocity = new double[capacity];
    this.offsetPositions = new double[capacity];
    this.blockStart = new int[capacity];
    this.blockWeight = new double[capacity];
    this.blockWeightedSum = new double[capacity];
    this.blockPinnedCount = new int[capacity];
    this.blockPinnedSum = new double[capacity];
  }

  /**
   * Returns the tangential speed of a roller surface, the rate at which it feeds a piece that does
   * not slip.
   *
   * @param angularVelocityRadPerSec shaft speed, in rad/s
   * @param radiusMeters outer radius of the roller, in meters
   * @return {@code angularVelocity * radius}, in m/s
   */
  static double tangentialFeedVelocity(
      final double angularVelocityRadPerSec, final double radiusMeters) {
    requireFinite(angularVelocityRadPerSec, "angularVelocityRadPerSec");
    requirePositiveFinite(radiusMeters, "radiusMeters");
    return angularVelocityRadPerSec * radiusMeters;
  }

  /**
   * Limits a piece speed to the soft-roller creep band.
   *
   * @param velocityMetersPerSecond speed of a piece along the chute, in m/s
   * @return the speed clamped to +/-{@link #SOFT_ROLLER_CREEP_LIMIT_METERS_PER_SECOND}
   */
  static double clampToCreep(final double velocityMetersPerSecond) {
    return Math.max(
        -SOFT_ROLLER_CREEP_LIMIT_METERS_PER_SECOND,
        Math.min(SOFT_ROLLER_CREEP_LIMIT_METERS_PER_SECOND, velocityMetersPerSecond));
  }

  /**
   * Returns the mass of one piece.
   *
   * @return piece mass, in kilograms
   */
  double pieceMassKilograms() {
    return pieceMassKilograms;
  }

  /**
   * Returns the smallest allowed distance between neighboring piece centers.
   *
   * @return minimum center-to-center spacing, in meters
   */
  double minimumSpacingMeters() {
    return minimumSpacingMeters;
  }

  /**
   * Returns the total kinetic energy of a set of pieces.
   *
   * @param velocitiesMetersPerSecond piece speeds along the chute, in m/s
   * @return {@code sum(0.5 * m * v^2)}, in joules
   */
  double kineticEnergyJoules(final double[] velocitiesMetersPerSecond) {
    double sumOfSquares = 0.0;
    for (double velocity : velocitiesMetersPerSecond) {
      sumOfSquares += velocity * velocity;
    }
    return 0.5 * pieceMassKilograms * sumOfSquares;
  }

  /**
   * Advances every piece in the chute by one step, in place.
   *
   * <p>Pieces must be ordered upstream to downstream. Their order never changes. Positions that
   * already overlap, for example from a spawn, are pushed apart in this step; that push moves
   * positions only and adds no speed.
   *
   * @param positionsMeters piece centers along the chute in nondecreasing order, in meters; updated
   * @param velocitiesMetersPerSecond piece speeds along the chute, in m/s; updated
   * @param rollers feed rollers whose nips do not overlap
   * @param stepSeconds length of the step, in seconds
   * @return energy bookkeeping of the step
   * @throws IllegalArgumentException if an input is not finite, the arrays differ in length or
   *     exceed the capacity, positions are out of order, or two roller nips overlap
   */
  StepResult step(
      final double[] positionsMeters,
      final double[] velocitiesMetersPerSecond,
      final List<Roller> rollers,
      final double stepSeconds) {
    requirePositiveFinite(stepSeconds, "stepSeconds");
    validatePieces(positionsMeters, velocitiesMetersPerSecond);
    validateRollers(rollers);
    final int count = positionsMeters.length;
    final double keBefore = kineticEnergyJoules(velocitiesMetersPerSecond);

    int heldCount = assignNips(positionsMeters, rollers);
    stepRollerInputJoules = 0.0;
    stepRollerBudgetJoules = 0.0;
    for (int r = 0; r < rollers.size(); r++) {
      driveRoller(r, rollers.get(r), velocitiesMetersPerSecond, count, stepSeconds);
    }
    final double input = stepRollerInputJoules;
    final double budget = stepRollerBudgetJoules;

    for (int i = 0; i < count; i++) {
      int nip = nipRollerIndex[i];
      if (nip < 0) {
        velocitiesMetersPerSecond[i] =
            applyChuteFriction(velocitiesMetersPerSecond[i], stepSeconds);
      } else if (rollers.get(nip).regime() != FeedRegime.DRIVE) {
        velocitiesMetersPerSecond[i] = clampToCreep(velocitiesMetersPerSecond[i]);
      }
    }

    for (int i = 0; i < count; i++) {
      positionsMeters[i] += velocitiesMetersPerSecond[i] * stepSeconds;
    }

    projectPositions(positionsMeters, rollers, count);
    int touching = poolTouchingVelocities(positionsMeters, velocitiesMetersPerSecond, rollers);

    final double keAfter = kineticEnergyJoules(velocitiesMetersPerSecond);
    return new StepResult(
        keBefore, keAfter, input, budget, keBefore + input - keAfter, touching, heldCount);
  }

  /** Records which roller nip holds each piece, and returns how many sit in a creep nip. */
  private int assignNips(final double[] positionsMeters, final List<Roller> rollers) {
    int held = 0;
    for (int i = 0; i < positionsMeters.length; i++) {
      nipRollerIndex[i] = -1;
      for (int r = 0; r < rollers.size(); r++) {
        if (rollers.get(r).contains(positionsMeters[i])) {
          nipRollerIndex[i] = r;
          if (rollers.get(r).regime() != FeedRegime.DRIVE) {
            held++;
          }
          break;
        }
      }
    }
    return held;
  }

  /**
   * Applies traction of one roller to its nip pieces, scaled to its power budget, and adds its net
   * energy input and its budget to the step accumulators.
   */
  private void driveRoller(
      final int rollerIndex,
      final Roller roller,
      final double[] velocities,
      final int count,
      final double stepSeconds) {
    final double target = roller.targetSpeedMetersPerSecond();
    final double maxDelta = roller.tractionLimitNewtons() / pieceMassKilograms * stepSeconds;
    // Net energy change as a function of a common impulse scale a: A * a^2 + B * a.
    double quadratic = 0.0;
    double linear = 0.0;
    int piecesInNip = 0;
    for (int i = 0; i < count; i++) {
      if (nipRollerIndex[i] != rollerIndex) {
        continue;
      }
      piecesInNip++;
      double delta = Math.max(-maxDelta, Math.min(maxDelta, target - velocities[i]));
      driveDeltaVelocity[i] = delta;
      quadratic += 0.5 * pieceMassKilograms * delta * delta;
      linear += pieceMassKilograms * velocities[i] * delta;
    }
    if (piecesInNip == 0) {
      return;
    }

    double tractionWork =
        roller.tractionLimitNewtons() * Math.abs(target) * stepSeconds * piecesInNip;
    double budget = Math.min(roller.maxPowerWatts() * stepSeconds, tractionWork);
    double scale = impulseScaleWithinBudget(quadratic, linear, budget);

    double gained = 0.0;
    for (int i = 0; i < count; i++) {
      if (nipRollerIndex[i] != rollerIndex) {
        continue;
      }
      double before = velocities[i];
      double after = before + scale * driveDeltaVelocity[i];
      velocities[i] = after;
      gained += 0.5 * pieceMassKilograms * (after * after - before * before);
    }
    stepRollerInputJoules += gained;
    stepRollerBudgetJoules += budget;
  }

  /**
   * Returns the largest impulse scale in [0, 1] whose energy gain {@code A a^2 + B a} stays within
   * the budget.
   */
  private static double impulseScaleWithinBudget(
      final double quadratic, final double linear, final double budget) {
    if (quadratic <= 0.0 || quadratic + linear <= budget) {
      return 1.0;
    }
    // Roots of A a^2 + B a - budget have a product of -budget / A <= 0, so the positive root is
    // the one in [0, 1). Pick the form that does not subtract nearly equal numbers.
    double root = Math.sqrt(linear * linear + 4.0 * quadratic * budget);
    double scale;
    if (linear >= 0.0) {
      double denominator = linear + root;
      // Both terms are zero only for a zero budget with no initial speed: no push is allowed.
      scale = denominator > 0.0 ? 2.0 * budget / denominator : 0.0;
    } else {
      scale = (root - linear) / (2.0 * quadratic);
    }
    return Math.max(0.0, Math.min(1.0, scale));
  }

  private double applyChuteFriction(final double velocity, final double stepSeconds) {
    double slowed = Math.abs(velocity) - chuteDecelerationMetersPerSecondSquared * stepSeconds;
    return slowed <= 0.0 ? 0.0 : Math.copySign(slowed, velocity);
  }

  private boolean isCreepHeld(final int pieceIndex, final List<Roller> rollers) {
    int nip = nipRollerIndex[pieceIndex];
    return nip >= 0 && rollers.get(nip).regime() != FeedRegime.DRIVE;
  }

  /**
   * Projects positions onto {@code s[i+1] - s[i] >= spacing}.
   *
   * <p>With {@code u[i] = s[i] - i * spacing} the constraint becomes {@code u} nondecreasing, and
   * the mass-weighted closest such {@code u} comes from pool-adjacent violators. A block that holds
   * a creep-held piece takes the mean of its held pieces only, the limit of infinite mass.
   */
  private void projectPositions(
      final double[] positions, final List<Roller> rollers, final int count) {
    int blocks = 0;
    for (int i = 0; i < count; i++) {
      double offset = positions[i] - i * minimumSpacingMeters;
      offsetPositions[i] = offset;
      blockStart[blocks] = i;
      blockWeight[blocks] = pieceMassKilograms;
      blockWeightedSum[blocks] = pieceMassKilograms * offset;
      boolean held = isCreepHeld(i, rollers);
      blockPinnedCount[blocks] = held ? 1 : 0;
      blockPinnedSum[blocks] = held ? offset : 0.0;
      blocks++;
      while (blocks > 1 && blockValue(blocks - 2) > blockValue(blocks - 1)) {
        mergeTopBlocks(blocks);
        blocks--;
      }
    }
    for (int b = 0; b < blocks; b++) {
      int end = b + 1 < blocks ? blockStart[b + 1] : count;
      if (end - blockStart[b] == 1) {
        // A lone piece keeps its predicted position exactly, without an offset round trip.
        continue;
      }
      double value = blockValue(b);
      for (int i = blockStart[b]; i < end; i++) {
        positions[i] = value + i * minimumSpacingMeters;
      }
    }
  }

  private double blockValue(final int block) {
    return blockPinnedCount[block] > 0
        ? blockPinnedSum[block] / blockPinnedCount[block]
        : blockWeightedSum[block] / blockWeight[block];
  }

  private void mergeTopBlocks(final int blocks) {
    int lower = blocks - 2;
    int upper = blocks - 1;
    blockWeight[lower] += blockWeight[upper];
    blockWeightedSum[lower] += blockWeightedSum[upper];
    blockPinnedCount[lower] += blockPinnedCount[upper];
    blockPinnedSum[lower] += blockPinnedSum[upper];
  }

  /**
   * Gives touching pieces that approach each other a common speed.
   *
   * <p>Within each run of touching pieces, pool-adjacent violators makes the speeds nondecreasing
   * downstream, so no pair closes further. A pooled group takes its momentum-weighted mean speed,
   * clamped to the creep band if it contains a creep-held piece. Both operations can only lower
   * kinetic energy.
   *
   * @return the number of touching neighbor pairs
   */
  private int poolTouchingVelocities(
      final double[] positions, final double[] velocities, final List<Roller> rollers) {
    final int count = positions.length;
    final double touchDistance = minimumSpacingMeters * (1.0 + TOUCH_TOLERANCE);
    int touching = 0;
    int runStart = 0;
    for (int i = 1; i <= count; i++) {
      boolean touchesPrevious = i < count && positions[i] - positions[i - 1] <= touchDistance;
      if (touchesPrevious) {
        touching++;
        continue;
      }
      if (i - runStart > 1) {
        poolRun(velocities, rollers, runStart, i);
      }
      runStart = i;
    }
    return touching;
  }

  private void poolRun(
      final double[] velocities, final List<Roller> rollers, final int start, final int end) {
    int blocks = 0;
    for (int i = start; i < end; i++) {
      blockStart[blocks] = i;
      blockWeight[blocks] = pieceMassKilograms;
      blockWeightedSum[blocks] = pieceMassKilograms * velocities[i];
      blockPinnedCount[blocks] = isCreepHeld(i, rollers) ? 1 : 0;
      blockPinnedSum[blocks] = 0.0;
      blocks++;
      while (blocks > 1 && pooledSpeed(blocks - 2) > pooledSpeed(blocks - 1)) {
        mergeTopBlocks(blocks);
        blocks--;
      }
    }
    for (int b = 0; b < blocks; b++) {
      int blockEnd = b + 1 < blocks ? blockStart[b + 1] : end;
      if (blockEnd - blockStart[b] == 1) {
        continue;
      }
      double speed = pooledSpeed(b);
      for (int i = blockStart[b]; i < blockEnd; i++) {
        velocities[i] = speed;
      }
    }
  }

  private double pooledSpeed(final int block) {
    double mean = blockWeightedSum[block] / blockWeight[block];
    return blockPinnedCount[block] > 0 ? clampToCreep(mean) : mean;
  }

  private void validatePieces(final double[] positions, final double[] velocities) {
    if (positions.length != velocities.length) {
      throw new IllegalArgumentException("positions and velocities must have the same length");
    }
    if (positions.length > capacity) {
      throw new IllegalArgumentException(
          "piece count " + positions.length + " exceeds capacity " + capacity);
    }
    for (int i = 0; i < positions.length; i++) {
      requireFinite(positions[i], "positionsMeters[" + i + "]");
      requireFinite(velocities[i], "velocitiesMetersPerSecond[" + i + "]");
      if (i > 0 && positions[i] < positions[i - 1]) {
        throw new IllegalArgumentException(
            "positionsMeters must be ordered upstream to downstream");
      }
    }
  }

  private static void validateRollers(final List<Roller> rollers) {
    for (int a = 0; a < rollers.size(); a++) {
      Roller first = rollers.get(a);
      for (int b = a + 1; b < rollers.size(); b++) {
        Roller second = rollers.get(b);
        double gap = Math.abs(first.positionMeters() - second.positionMeters());
        if (gap <= first.nipHalfWidthMeters() + second.nipHalfWidthMeters()) {
          throw new IllegalArgumentException("roller nips " + a + " and " + b + " overlap");
        }
      }
    }
  }

  private static void requireFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(fieldName + " must be finite");
    }
  }

  private static void requirePositiveFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(fieldName + " must be finite and > 0");
    }
  }

  private static void requireNonNegativeFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(fieldName + " must be finite and >= 0");
    }
  }
}
