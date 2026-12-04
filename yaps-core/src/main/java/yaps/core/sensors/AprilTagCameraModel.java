// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import java.util.Objects;

/**
 * Brown-Conrady pinhole camera model with radial/tangential distortion, motion-blur rejection, and
 * range-dependent AprilTag pose uncertainty.
 */
public final class AprilTagCameraModel {

  private final CameraCalibration calibration;

  /**
   * Intrinsics and shutter parameters for a simulated AprilTag camera.
   *
   * @param name descriptive camera preset identifier
   * @param focalLengthXPixels horizontal focal length in pixels
   * @param focalLengthYPixels vertical focal length in pixels
   * @param principalPointXPixels optical center X in pixels
   * @param principalPointYPixels optical center Y in pixels
   * @param imageWidthPixels sensor width in pixels
   * @param imageHeightPixels sensor height in pixels
   * @param radialDistortionPrimary Brown-Conrady k1 radial distortion coefficient
   * @param radialDistortionSecondary Brown-Conrady k2 radial distortion coefficient
   * @param tangentialDistortionPrimary Brown-Conrady p1 tangential distortion coefficient
   * @param tangentialDistortionSecondary Brown-Conrady p2 tangential distortion coefficient
   * @param exposureSeconds shutter exposure duration in seconds
   * @param maxBlurPixels maximum tolerable motion blur before tag detection drops out
   * @param pipelineLatencySeconds capture-to-result vision pipeline latency in seconds
   */
  public record CameraCalibration(
      String name,
      double focalLengthXPixels,
      double focalLengthYPixels,
      double principalPointXPixels,
      double principalPointYPixels,
      int imageWidthPixels,
      int imageHeightPixels,
      double radialDistortionPrimary,
      double radialDistortionSecondary,
      double tangentialDistortionPrimary,
      double tangentialDistortionSecondary,
      double exposureSeconds,
      double maxBlurPixels,
      double pipelineLatencySeconds) {

    /** Limelight 4 1280x800 global-shutter preset. */
    public static final CameraCalibration LIMELIGHT_FOUR =
        new CameraCalibration(
            "limelight_four",
            910.0,
            910.0,
            640.0,
            400.0,
            1280,
            800,
            -0.06,
            0.012,
            0.0005,
            -0.0004,
            0.0025,
            8.0,
            0.018);

    /** PhotonVision OV9281 1280x800 global-shutter preset. */
    public static final CameraCalibration PHOTON_GLOBAL_SHUTTER =
        new CameraCalibration(
            "photon_global_shutter",
            860.0,
            860.0,
            640.0,
            400.0,
            1280,
            800,
            -0.08,
            0.015,
            0.0003,
            -0.0003,
            0.0020,
            8.0,
            0.024);

    /** Validates intrinsic dimensions and timing bounds. */
    public CameraCalibration {
      Objects.requireNonNull(name, "name must not be null");
      if (focalLengthXPixels <= 0.0 || focalLengthYPixels <= 0.0) {
        throw new IllegalArgumentException("Focal lengths must be > 0");
      }
      if (imageWidthPixels <= 0 || imageHeightPixels <= 0) {
        throw new IllegalArgumentException("Image dimensions must be > 0");
      }
      if (exposureSeconds < 0.0 || maxBlurPixels <= 0.0 || pipelineLatencySeconds < 0.0) {
        throw new IllegalArgumentException("Exposure, blur limit, and latency must be valid");
      }
    }
  }

  /**
   * Projected image-plane observation and estimated pose uncertainty for an AprilTag.
   *
   * @param pixelU distorted horizontal pixel coordinate
   * @param pixelV distorted vertical pixel coordinate
   * @param blurPixels estimated shutter motion blur in pixels
   * @param estimatedPositionStdDevMeters estimated 3D translation standard deviation in meters
   * @param detected whether the tag lies inside the image bounds and below the blur threshold
   */
  public record TagObservation(
      double pixelU,
      double pixelV,
      double blurPixels,
      double estimatedPositionStdDevMeters,
      boolean detected) {}

  /**
   * Creates an AprilTag camera model from calibration intrinsics.
   *
   * @param calibration camera intrinsic and shutter calibration
   */
  public AprilTagCameraModel(final CameraCalibration calibration) {
    this.calibration = Objects.requireNonNull(calibration, "calibration must not be null");
  }

  /**
   * Returns the calibration backing this camera model.
   *
   * @return camera calibration
   */
  public CameraCalibration calibration() {
    return calibration;
  }

  /**
   * Projects a camera-frame 3D tag center (+X right, +Y down, +Z forward) with Brown-Conrady
   * distortion and motion-blur gating.
   *
   * @param cameraXMeters target X coordinate in camera optical frame (meters right)
   * @param cameraYMeters target Y coordinate in camera optical frame (meters down)
   * @param cameraZMeters target depth Z in camera optical frame (meters forward)
   * @param angularSpeedRadPerSec chassis/camera angular speed magnitude in rad/s
   * @return projected observation and uncertainty estimate
   */
  public TagObservation projectTag(
      final double cameraXMeters,
      final double cameraYMeters,
      final double cameraZMeters,
      final double angularSpeedRadPerSec) {
    if (!Double.isFinite(cameraXMeters)
        || !Double.isFinite(cameraYMeters)
        || !Double.isFinite(cameraZMeters)
        || !Double.isFinite(angularSpeedRadPerSec)) {
      throw new IllegalArgumentException("Projection inputs must be finite");
    }
    if (cameraZMeters <= 0.05) {
      return new TagObservation(0.0, 0.0, 0.0, Double.POSITIVE_INFINITY, false);
    }

    double xNorm = cameraXMeters / cameraZMeters;
    double yNorm = cameraYMeters / cameraZMeters;
    double r2 = xNorm * xNorm + yNorm * yNorm;
    double r4 = r2 * r2;
    double radial =
        1.0
            + calibration.radialDistortionPrimary() * r2
            + calibration.radialDistortionSecondary() * r4;

    double xDist =
        xNorm * radial
            + 2.0 * calibration.tangentialDistortionPrimary() * xNorm * yNorm
            + calibration.tangentialDistortionSecondary() * (r2 + 2.0 * xNorm * xNorm);
    double yDist =
        yNorm * radial
            + calibration.tangentialDistortionPrimary() * (r2 + 2.0 * yNorm * yNorm)
            + 2.0 * calibration.tangentialDistortionSecondary() * xNorm * yNorm;

    double u = calibration.focalLengthXPixels() * xDist + calibration.principalPointXPixels();
    double v = calibration.focalLengthYPixels() * yDist + calibration.principalPointYPixels();

    double blurPixels =
        Math.abs(angularSpeedRadPerSec)
            * calibration.exposureSeconds()
            * calibration.focalLengthXPixels();
    boolean inBounds =
        u >= 0.0
            && u < calibration.imageWidthPixels()
            && v >= 0.0
            && v < calibration.imageHeightPixels();
    boolean detected = inBounds && blurPixels <= calibration.maxBlurPixels();

    double rangeMeters =
        Math.sqrt(
            cameraXMeters * cameraXMeters
                + cameraYMeters * cameraYMeters
                + cameraZMeters * cameraZMeters);
    double stdDevMeters = 0.01 + 0.015 * rangeMeters * rangeMeters * (1.0 + 0.25 * blurPixels);

    return new TagObservation(u, v, blurPixels, stdDevMeters, detected);
  }
}
