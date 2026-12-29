// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.Locale;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.nativebridge.GeomOverlap;
import yaps.core.nativebridge.NativePhysicsBridge;

/**
 * Refuses to put a custom robot inside a part of the field. MuJoCo would push it out in a few
 * steps, which can throw it several meters into the air.
 */
final class StartPoseCheck {

  /**
   * Overlap that is still allowed, so that robot code can reset the pose while the robot touches a
   * wall.
   *
   * <p>MuJoCo contacts are soft. A 48 kg box that drives into the Hub or a bending wall at 4.5 m/s
   * is up to 9 mm inside it. More overlap than this limit is not safe: MuJoCo then shoots that box
   * out of the Hub at 5 m/s from 20 mm, at 12 m/s from 50 mm, and into the air from 200 mm.
   */
  static final double ALLOWED_OVERLAP_METERS = 0.02;

  private final WorldSetup setup;
  private final NativePhysicsBridge bridge;

  StartPoseCheck(final WorldSetup setup, final NativePhysicsBridge bridge) {
    this.setup = setup;
    this.bridge = bridge;
  }

  /**
   * Checks a pose with the mechanisms where they are now.
   *
   * @param robotBody index of the robot's root body
   * @param pose pose to check
   * @param method config method or setter to name in the message
   */
  void requireFree(final int robotBody, final ChassisState pose, final String method) {
    GeomOverlap overlap =
        bridge
            .findOverlap(robotBody, pose.x, pose.y, pose.z, pose.qw, pose.qx, pose.qy, pose.qz)
            .orElse(null);
    if (overlap != null && overlap.depthMeters() > ALLOWED_OVERLAP_METERS) {
      throw new RobotSimConfigurationException(
          method,
          String.format(
              Locale.ROOT,
              "the custom robot would be %.0f mm inside %s at x = %.2f m, y = %.2f m, measured from"
                  + " the blue corner. Move it to a free place with SimWorld.setSimPose(...)",
              1000.0 * overlap.depthMeters(),
              describe(overlap),
              pose.x,
              pose.y));
    }
  }

  /** Names a part as the field config does. Its geoms have names of their own. */
  private String describe(final GeomOverlap overlap) {
    String name = overlap.geomName().isEmpty() ? overlap.bodyName() : overlap.geomName();
    for (int i = 0; i < setup.obstacles().size(); i++) {
      if (name.equals("obs_" + i)) {
        return "the obstacle '" + setup.obstacles().get(i).name() + "'";
      }
    }
    ArenaFieldConfig field = setup.field();
    if (field != null) {
      for (ArenaFieldConfig.FieldRamp ramp : field.ramps()) {
        if (name.equals(ramp.name() + "_a") || name.equals(ramp.name() + "_b")) {
          return "the ramp '" + ramp.name() + "'";
        }
      }
    }
    return name.isEmpty() ? "an unnamed part of the field" : "the field part '" + name + "'";
  }
}
