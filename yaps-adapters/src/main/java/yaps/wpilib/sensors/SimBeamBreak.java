// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib.sensors;

import java.util.Objects;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.nativebridge.NativePhysicsBridge;

/**
 * A simulated beam break, such as one that counts game pieces in an indexer.
 *
 * <pre>{@code
 * SimBeamBreak beam =
 *     new SimBeamBreak(
 *         bridge, "chassis", new Translation3d(0.2, 0.3, 0.1), new Translation3d(0.2, -0.3, 0.1));
 *
 * // After every step:
 * beam.update();
 * boolean hasPiece = beam.isBlocked();
 * }</pre>
 *
 * <p>The beam passes through the geoms of the body that carries it. Everything else blocks it, also
 * bodies attached to that body, such as an arm. Load the scene before you create the sensor, and
 * create it again after you load another one.
 */
public final class SimBeamBreak {

  private final BodyMountedRays rays;
  private boolean blocked;

  /**
   * Mounts a beam break on a body.
   *
   * @param bridge bridge with a loaded scene
   * @param bodyName name of the body that carries the sensor
   * @param emitter start of the beam in the frame of the body
   * @param receiver end of the beam in the frame of the body
   * @throws IllegalArgumentException if there is no such body, or if the two points are the same or
   *     not finite
   */
  public SimBeamBreak(
      final NativePhysicsBridge bridge,
      final String bodyName,
      final Translation3d emitter,
      final Translation3d receiver) {
    Objects.requireNonNull(emitter, "emitter must not be null");
    Objects.requireNonNull(receiver, "receiver must not be null");
    Translation3d beam = receiver.minus(emitter);
    double length = beam.getNorm();
    this.rays =
        new BodyMountedRays(
            bridge,
            bodyName,
            emitter,
            Rotation3d.ZERO,
            new Translation3d[] {length > 0.0 ? beam.div(length) : beam},
            length);
  }

  /** Measures again. Call it after every step in which you read the sensor. */
  public void update() {
    blocked = rays.cast().hasHit(0);
  }

  /**
   * Returns whether something was between the emitter and the receiver at the last {@link #update}.
   *
   * <p>Many real sensors report the opposite, {@code true} for a free beam. A piece that is so
   * large that it covers the emitter and the receiver at once is not seen.
   *
   * @return {@code true} if the beam is blocked, {@code false} before the first update
   */
  public boolean isBlocked() {
    return blocked;
  }
}
