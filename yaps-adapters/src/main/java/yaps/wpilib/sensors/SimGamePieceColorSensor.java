// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib.sensors;

import static org.wpilib.units.Units.Meters;

import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Distance;
import yaps.core.field.AllianceColor;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RaycastBatch;

/**
 * A simulated color sensor that tells which game piece is in front of it, and of which alliance.
 *
 * <p>It looks along its own +X axis and sees only the first thing in its way, so a wall or an
 * unknown object in front of a piece hides the piece. It looks through the geoms of the body that
 * carries it. Load the scene before you create the sensor, and create it again after you load
 * another one.
 */
public final class SimGamePieceColorSensor {

  /**
   * A game piece that the sensor knows.
   *
   * @param bodyName name of the body in the MJCF
   * @param color alliance whose color the piece has
   */
  public record GamePieceSlot(String bodyName, AllianceColor color) {

    /** Checks that both values are set. */
    public GamePieceSlot {
      Objects.requireNonNull(bodyName, "bodyName must not be null");
      Objects.requireNonNull(color, "color must not be null");
    }
  }

  private static final int NO_SLOT = -1;

  private final BodyMountedRays rays;
  private final List<Optional<AllianceColor>> slotColors;
  private final int[] slotOfBody;
  private int slot = NO_SLOT;

  /**
   * Mounts a color sensor on a body.
   *
   * @param bridge bridge with a loaded scene
   * @param bodyName name of the body that carries the sensor
   * @param bodyToSensor place of the sensor in the frame of the body; it looks along its +X axis
   * @param range farthest distance at which it still recognizes a color
   * @param slots game pieces to recognize; their order gives the slot numbers
   * @throws IllegalArgumentException if a body does not exist or is listed twice, or if the range
   *     is not finite and positive
   */
  public SimGamePieceColorSensor(
      final NativePhysicsBridge bridge,
      final String bodyName,
      final Transform3d bodyToSensor,
      final Distance range,
      final List<GamePieceSlot> slots) {
    this.rays =
        new BodyMountedRays(
            bridge,
            bodyName,
            bodyToSensor.getTranslation(),
            bodyToSensor.getRotation(),
            new Translation3d[] {new Translation3d(1.0, 0.0, 0.0)},
            range.in(Meters));
    this.slotColors = slots.stream().map(piece -> Optional.of(piece.color())).toList();
    this.slotOfBody = new int[bridge.bodyNames().size()];
    Arrays.fill(slotOfBody, NO_SLOT);
    for (int i = 0; i < slots.size(); i++) {
      String name = slots.get(i).bodyName();
      int body = BodyMountedRays.requireBody(bridge, name);
      if (slotOfBody[body] != NO_SLOT) {
        throw new IllegalArgumentException("The game piece '" + name + "' is listed twice.");
      }
      slotOfBody[body] = i;
    }
  }

  /** Measures again. Call it after every step in which you read the sensor. */
  public void update() {
    RaycastBatch hits = rays.cast();
    int body = hits.hitBodyIndex(0);
    slot = body < 0 ? NO_SLOT : slotOfBody[body];
  }

  /**
   * Returns which game piece the sensor saw at the last {@link #update}.
   *
   * @return position in the list of slots, or -1 if it saw none of them
   */
  public int getSlot() {
    return slot;
  }

  /**
   * Returns the color of the game piece that the sensor saw at the last {@link #update}.
   *
   * @return color, or empty if it saw no known game piece
   */
  public Optional<AllianceColor> getColor() {
    return slot == NO_SLOT ? Optional.empty() : slotColors.get(slot);
  }
}
