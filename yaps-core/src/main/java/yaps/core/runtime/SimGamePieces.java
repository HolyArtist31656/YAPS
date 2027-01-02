// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.ArrayList;
import java.util.List;
import java.util.function.IntFunction;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.field.AllianceColor;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/**
 * The game pieces of a {@link SimWorld}. Get them with {@link SimWorld#getGamePieces}.
 *
 * <p>The world has a fixed number of pieces, numbered from 0. A piece is either in play or parked
 * on a shelf far outside the field. All pieces start parked. Positions, velocities and spins use
 * the origin and the axes of {@link SimWorldConfig#withFieldOrigin}.
 *
 * <pre>{@code
 * int piece = world.getGamePieces().launch(shooterPosition, shotVelocity);
 * if (piece < 0) {
 *   // All pieces are in play. Raise withGamePieceCount(...).
 * }
 * }</pre>
 */
@SuppressWarnings("deprecation") // Wraps the engine.
public final class SimGamePieces {

  /**
   * A game piece that went into a scoring funnel.
   *
   * @param index number of the piece
   * @param alliance alliance that owns the funnel
   */
  public record ScoredGamePiece(int index, AllianceColor alliance) {}

  private final YapsWorld engine;
  private final FieldFrame frame;
  private final List<ArenaFieldConfig.ScoringFunnel> funnels;

  SimGamePieces(
      final YapsWorld engine,
      final FieldFrame frame,
      final List<ArenaFieldConfig.ScoringFunnel> funnels) {
    this.engine = engine;
    this.frame = frame;
    this.funnels = List.copyOf(funnels);
  }

  /**
   * Returns the number of game pieces, with the parked ones.
   *
   * @return game piece count
   */
  public int getCount() {
    return engine.gamePieceCount();
  }

  /**
   * Returns whether a piece is in play.
   *
   * @param index number of the piece
   * @return {@code true} if it is on the field, {@code false} if it is parked
   */
  public boolean isActive(final int index) {
    return engine.isGamePieceActive(requireIndex(index));
  }

  /**
   * Puts a piece on the field, at rest.
   *
   * @param index number of the piece
   * @param position center of the piece
   */
  public void place(final int index, final Translation3d position) {
    requireFinite(position, "position");
    engine.setGamePiecePose(
        requireIndex(index),
        frame.toBlueX(position.getX()),
        frame.toBlueY(position.getY()),
        position.getZ(),
        true);
  }

  /**
   * Launches the parked piece with the lowest number, without spin.
   *
   * @param position center of the piece at launch
   * @param velocityMps velocity in meters per second along the axes of the field
   * @return number of the launched piece, or {@code -1} if all pieces are in play
   */
  public int launch(final Translation3d position, final Translation3d velocityMps) {
    for (int i = 0; i < engine.gamePieceCount(); i++) {
      if (!engine.isGamePieceActive(i)) {
        launch(i, position, velocityMps, Translation3d.ZERO);
        return i;
      }
    }
    return -1;
  }

  /**
   * Launches one piece with spin. A piece that is already in play is moved to the new position.
   *
   * @param index number of the piece
   * @param position center of the piece at launch
   * @param velocityMps velocity in meters per second along the axes of the field
   * @param angularVelocityRadPerSec spin in radians per second about the axes of the field;
   *     backspin on a shot along +X is a negative Y value
   */
  public void launch(
      final int index,
      final Translation3d position,
      final Translation3d velocityMps,
      final Translation3d angularVelocityRadPerSec) {
    requireFinite(position, "position");
    requireFinite(velocityMps, "velocityMps");
    requireFinite(angularVelocityRadPerSec, "angularVelocityRadPerSec");
    engine.launchGamePiece(
        requireIndex(index),
        frame.toBlueX(position.getX()),
        frame.toBlueY(position.getY()),
        position.getZ(),
        frame.toBlueDirection(velocityMps.getX()),
        frame.toBlueDirection(velocityMps.getY()),
        velocityMps.getZ(),
        frame.toBlueDirection(angularVelocityRadPerSec.getX()),
        frame.toBlueDirection(angularVelocityRadPerSec.getY()),
        angularVelocityRadPerSec.getZ());
  }

  /**
   * Takes a piece off the field, for example when a robot picks it up.
   *
   * @param index number of the piece
   */
  public void park(final int index) {
    engine.parkGamePiece(requireIndex(index));
  }

  /**
   * Returns the poses of all pieces in play. The rolling of a piece is left out, so all have the
   * same rotation: zero, or 180 degrees about Z from {@link FieldOrigin#CENTER_RED}. {@link
   * #getOrientedPoses} includes it.
   *
   * @param origin origin of the returned poses
   * @return poses in the order of the piece numbers
   */
  public List<Pose3d> getPoses(final FieldOrigin origin) {
    return activePoses(engine::gamePiecePoseBlueOrigin, origin);
  }

  /**
   * Returns the poses of all pieces in play with their rotation, so that you can see them spin and
   * roll. A piece has no rotation when it is placed or launched.
   *
   * <p>Read the quaternion with {@code pose.getRotation().getQuaternion()}. It always has length 1.
   *
   * @param origin origin of the returned poses
   * @return poses in the order of the piece numbers, with the same positions as {@link #getPoses}
   */
  public List<Pose3d> getOrientedPoses(final FieldOrigin origin) {
    return activePoses(engine::orientedGamePiecePoseBlueOrigin, origin);
  }

  private List<Pose3d> activePoses(
      final IntFunction<TelemetryPose> bluePose, final FieldOrigin origin) {
    List<Pose3d> poses = new ArrayList<>();
    for (int i = 0; i < engine.gamePieceCount(); i++) {
      if (engine.isGamePieceActive(i)) {
        poses.add(engine.fromBlueOrigin(bluePose.apply(i), origin).toPose3d());
      }
    }
    return List.copyOf(poses);
  }

  /**
   * Parks the pieces that are inside a scoring funnel and returns them. Each score is returned
   * once.
   *
   * <p>Call it every robot period, or fast pieces can fall through a funnel unnoticed. The funnels
   * come from {@link SimWorldConfig#withSeasonField(String)} or {@code withField(...)}.
   *
   * @return pieces scored since the last call
   */
  public List<ScoredGamePiece> pollScored() {
    List<ScoredGamePiece> scored = new ArrayList<>();
    for (int i = 0; i < engine.gamePieceCount(); i++) {
      ArenaFieldConfig.ScoringFunnel funnel = engine.capturingFunnel(i, funnels);
      if (funnel != null) {
        engine.parkGamePiece(i);
        scored.add(new ScoredGamePiece(i, funnel.alliance()));
      }
    }
    return List.copyOf(scored);
  }

  /**
   * Parks the pieces that are more than 0.25 m outside the field and returns them.
   *
   * @return numbers of the pieces that left the field since the last call
   */
  public List<Integer> pollOutOfBounds() {
    List<Integer> lost = new ArrayList<>();
    for (int i = 0; i < engine.gamePieceCount(); i++) {
      if (engine.isOutOfBounds(i)) {
        engine.parkGamePiece(i);
        lost.add(i);
      }
    }
    return List.copyOf(lost);
  }

  private int requireIndex(final int index) {
    if (index < 0 || index >= engine.gamePieceCount()) {
      throw new IllegalArgumentException(
          "There is no game piece "
              + index
              + ". The world has "
              + engine.gamePieceCount()
              + ", set by SimWorldConfig.withGamePieceCount(int).");
    }
    return index;
  }

  private static void requireFinite(final Translation3d vector, final String name) {
    if (!Double.isFinite(vector.getX() + vector.getY() + vector.getZ())) {
      throw new IllegalArgumentException(name + " must be finite, but is " + vector);
    }
  }
}
