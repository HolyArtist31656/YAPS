// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.field.FieldOrigin;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/**
 * The moving parts of a field pack. Get them with {@link SimWorld#getFieldParts}.
 *
 * <p>These are the named bodies with a joint in {@code SeasonFieldProvider.mjcfFieldFragment()}.
 * They collide with every robot, also with one from {@code RobotSimConfig.withRobotModel(...)}, and
 * can have any shape. A body with a {@code <freejoint/>} is loose, so you can also place and launch
 * it.
 */
@SuppressWarnings("deprecation") // Wraps the engine.
public final class SimFieldParts {
  private final YapsWorld engine;

  SimFieldParts(final YapsWorld engine) {
    this.engine = engine;
  }

  /**
   * Returns the names of the parts.
   *
   * @return body names in the order of the MJCF
   */
  public List<String> getNames() {
    return engine.fieldPartNames();
  }

  /**
   * Returns where a part is.
   *
   * @param name body name in the MJCF
   * @param origin origin of the returned pose
   * @return pose of the body
   * @throws IllegalArgumentException if there is no such part
   */
  public Pose3d getPose(final String name, final FieldOrigin origin) {
    return engine.fromBlueOrigin(engine.fieldPartPose(name), origin).toPose3d();
  }

  /**
   * Moves a loose part and stops it.
   *
   * @param name body name in the MJCF
   * @param pose new pose from the blue origin
   * @throws IllegalArgumentException if there is no such part, or if it has no free joint
   */
  public void place(final String name, final Pose3d pose) {
    Objects.requireNonNull(pose, "pose must not be null");
    requireFinite(pose.getTranslation(), "pose");
    Quaternion rotation = pose.getRotation().getQuaternion();
    engine.setFieldPartPose(
        name,
        new TelemetryPose(
            pose.getX(),
            pose.getY(),
            pose.getZ(),
            rotation.getW(),
            rotation.getX(),
            rotation.getY(),
            rotation.getZ()));
  }

  /**
   * Moves a loose part and gives it a velocity.
   *
   * @param name body name in the MJCF
   * @param pose pose at launch from the blue origin
   * @param velocityMps velocity in meters per second along the axes of the field
   * @param angularVelocityRadPerSec spin in radians per second about the axes of the field
   * @throws IllegalArgumentException if there is no such part, or if it has no free joint
   */
  public void launch(
      final String name,
      final Pose3d pose,
      final Translation3d velocityMps,
      final Translation3d angularVelocityRadPerSec) {
    requireFinite(velocityMps, "velocityMps");
    requireFinite(angularVelocityRadPerSec, "angularVelocityRadPerSec");
    place(name, pose);
    engine.setFieldPartVelocity(
        name,
        velocityMps.getX(),
        velocityMps.getY(),
        velocityMps.getZ(),
        angularVelocityRadPerSec.getX(),
        angularVelocityRadPerSec.getY(),
        angularVelocityRadPerSec.getZ());
  }

  private static void requireFinite(final Translation3d value, final String name) {
    Objects.requireNonNull(value, name + " must not be null");
    if (!Double.isFinite(value.getX())
        || !Double.isFinite(value.getY())
        || !Double.isFinite(value.getZ())) {
      throw new IllegalArgumentException(name + " must be finite, but is " + value);
    }
  }
}
