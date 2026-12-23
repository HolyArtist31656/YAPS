// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import java.util.Objects;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;

/**
 * Coordinate-frame converter and flat double-array serializer for AdvantageScope 3D pose telemetry.
 */
public final class AdvantageScopePoseBridge {

  private final double fieldLengthMeters;
  private final double fieldWidthMeters;

  /**
   * 3D rigid-body pose represented by translation and unit quaternion {@code (w, x, y, z)}.
   *
   * @param xMeters X position in meters
   * @param yMeters Y position in meters
   * @param zMeters Z position in meters
   * @param qw quaternion W component
   * @param qx quaternion X component
   * @param qy quaternion Y component
   * @param qz quaternion Z component
   */
  public record TelemetryPose(
      double xMeters, double yMeters, double zMeters, double qw, double qx, double qy, double qz) {

    /**
     * Serializes this pose into the 7-element AdvantageScope double array layout.
     *
     * @return {@code [x, y, z, qw, qx, qy, qz]} array
     */
    public double[] toDoubleArray() {
      return new double[] {xMeters, yMeters, zMeters, qw, qx, qy, qz};
    }

    /**
     * Expresses this pose in the frame of another pose.
     *
     * @param reference pose of the new frame, given in the same frame as this pose
     * @return this pose as seen from {@code reference}
     */
    public TelemetryPose relativeTo(final TelemetryPose reference) {
      Objects.requireNonNull(reference, "reference must not be null");
      double w = reference.qw;
      double x = -reference.qx;
      double y = -reference.qy;
      double z = -reference.qz;
      double dx = xMeters - reference.xMeters;
      double dy = yMeters - reference.yMeters;
      double dz = zMeters - reference.zMeters;
      // Rotate d by the inverse reference q = (w, u): d + w * t + u x t with t = 2 * u x d.
      double tx = 2.0 * (y * dz - z * dy);
      double ty = 2.0 * (z * dx - x * dz);
      double tz = 2.0 * (x * dy - y * dx);
      return new TelemetryPose(
          dx + w * tx + y * tz - z * ty,
          dy + w * ty + z * tx - x * tz,
          dz + w * tz + x * ty - y * tx,
          w * qw - x * qx - y * qy - z * qz,
          w * qx + x * qw + y * qz - z * qy,
          w * qy - x * qz + y * qw + z * qx,
          w * qz + x * qy - y * qx + z * qw);
    }

    /**
     * Converts this pose to WPILib's type.
     *
     * @return equivalent pose
     */
    public Pose3d toPose3d() {
      return new Pose3d(
          new Translation3d(xMeters, yMeters, zMeters),
          new Rotation3d(new Quaternion(qw, qx, qy, qz)));
    }
  }

  /**
   * Creates an AdvantageScope pose bridge for a field of the specified dimensions.
   *
   * @param fieldLengthMeters total field length along X in meters
   * @param fieldWidthMeters total field width along Y in meters
   */
  public AdvantageScopePoseBridge(final double fieldLengthMeters, final double fieldWidthMeters) {
    if (!Double.isFinite(fieldLengthMeters) || fieldLengthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldLengthMeters must be finite and > 0");
    }
    if (!Double.isFinite(fieldWidthMeters) || fieldWidthMeters <= 0.0) {
      throw new IllegalArgumentException("fieldWidthMeters must be finite and > 0");
    }
    this.fieldLengthMeters = fieldLengthMeters;
    this.fieldWidthMeters = fieldWidthMeters;
  }

  /**
   * Moves a Blue-origin NWU pose to the center of the field, without turning it.
   *
   * <p>X still points to the red wall. AdvantageScope's Center/Red is {@link #toCenterRed}.
   *
   * @param blueOriginPose pose in standard Blue-origin NWU field coordinates
   * @return pose relative to field center
   */
  public TelemetryPose toCenterOrigin(final TelemetryPose blueOriginPose) {
    Objects.requireNonNull(blueOriginPose, "blueOriginPose must not be null");
    return new TelemetryPose(
        blueOriginPose.xMeters() - 0.5 * fieldLengthMeters,
        blueOriginPose.yMeters() - 0.5 * fieldWidthMeters,
        blueOriginPose.zMeters(),
        blueOriginPose.qw(),
        blueOriginPose.qx(),
        blueOriginPose.qy(),
        blueOriginPose.qz());
  }

  /**
   * Rotates a Blue-origin NWU pose by 180 degrees into Red-alliance field coordinates.
   *
   * @param blueOriginPose pose in standard Blue-origin NWU field coordinates
   * @return equivalent pose in rotated Red-alliance coordinates
   */
  public TelemetryPose toRedAllianceFrame(final TelemetryPose blueOriginPose) {
    Objects.requireNonNull(blueOriginPose, "blueOriginPose must not be null");
    // Left-multiply quaternion by q_z(pi) = (0, 0, 0, 1): (0,0,0,1)*(w,x,y,z) = (-z, -y, x, w).
    return new TelemetryPose(
        fieldLengthMeters - blueOriginPose.xMeters(),
        fieldWidthMeters - blueOriginPose.yMeters(),
        blueOriginPose.zMeters(),
        -blueOriginPose.qz(),
        -blueOriginPose.qy(),
        blueOriginPose.qx(),
        blueOriginPose.qw());
  }

  /**
   * Converts a Blue-origin NWU pose to the center of the field with X toward the blue wall.
   *
   * <p>This is the field frame of WPILib 2027, which AdvantageScope calls Center/Red. It is {@link
   * #toCenterOrigin} turned by 180 degrees around the vertical axis.
   *
   * @param blueOriginPose pose in standard Blue-origin NWU field coordinates
   * @return equivalent pose in the Center/Red frame
   */
  public TelemetryPose toCenterRed(final TelemetryPose blueOriginPose) {
    TelemetryPose red = toRedAllianceFrame(blueOriginPose);
    return new TelemetryPose(
        red.xMeters() - 0.5 * fieldLengthMeters,
        red.yMeters() - 0.5 * fieldWidthMeters,
        red.zMeters(),
        red.qw(),
        red.qx(),
        red.qy(),
        red.qz());
  }
}
