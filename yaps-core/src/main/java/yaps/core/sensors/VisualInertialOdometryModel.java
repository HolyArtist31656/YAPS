// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

/** QuestNav-style 6-DoF visual-inertial odometry drift and shock tracking-loss simulator. */
public final class VisualInertialOdometryModel {

  private final double translationalDriftRatio;
  private final double yawDriftRadPerMeter;
  private final double shockDropoutAccelMpsSq;
  private double accumulatedDistanceMeters;
  private double accumulatedDriftXMeters;
  private double accumulatedDriftYMeters;
  private double accumulatedYawDriftRad;
  private boolean trackingHealthy = true;

  /**
   * Simulated visual-inertial odometry pose estimate with tracking status.
   *
   * @param estimatedXMeters drifted X position in meters
   * @param estimatedYMeters drifted Y position in meters
   * @param estimatedYawRad drifted yaw angle in radians
   * @param totalDistanceMeters cumulative distance traveled since last relocalization
   * @param trackingHealthy whether VIO tracking remains locked without shock dropout
   */
  public record VioEstimate(
      double estimatedXMeters,
      double estimatedYMeters,
      double estimatedYawRad,
      double totalDistanceMeters,
      boolean trackingHealthy) {}

  /**
   * Creates a VIO drift and dropout model.
   *
   * @param translationalDriftRatio position drift per meter traveled (e.g. 0.005 for 0.5%)
   * @param yawDriftRadPerMeter heading drift in radians per meter traveled
   * @param shockDropoutAccelMpsSq impact acceleration threshold triggering tracking dropout
   */
  public VisualInertialOdometryModel(
      final double translationalDriftRatio,
      final double yawDriftRadPerMeter,
      final double shockDropoutAccelMpsSq) {
    if (!Double.isFinite(translationalDriftRatio) || translationalDriftRatio < 0.0) {
      throw new IllegalArgumentException("translationalDriftRatio must be finite and >= 0");
    }
    if (!Double.isFinite(yawDriftRadPerMeter) || yawDriftRadPerMeter < 0.0) {
      throw new IllegalArgumentException("yawDriftRadPerMeter must be finite and >= 0");
    }
    if (!Double.isFinite(shockDropoutAccelMpsSq) || shockDropoutAccelMpsSq <= 0.0) {
      throw new IllegalArgumentException("shockDropoutAccelMpsSq must be finite and > 0");
    }
    this.translationalDriftRatio = translationalDriftRatio;
    this.yawDriftRadPerMeter = yawDriftRadPerMeter;
    this.shockDropoutAccelMpsSq = shockDropoutAccelMpsSq;
  }

  /**
   * Advances the VIO estimate by a ground-truth displacement and chassis shock acceleration.
   *
   * @param trueXMeters ground-truth world X in meters
   * @param trueYMeters ground-truth world Y in meters
   * @param trueYawRad ground-truth world yaw in radians
   * @param stepDistanceMeters non-negative path distance traveled during this tick
   * @param impactAccelMpsSq peak chassis linear acceleration magnitude during this tick
   * @return simulated VIO pose estimate and tracking health
   */
  public VioEstimate update(
      final double trueXMeters,
      final double trueYMeters,
      final double trueYawRad,
      final double stepDistanceMeters,
      final double impactAccelMpsSq) {
    if (!Double.isFinite(stepDistanceMeters) || stepDistanceMeters < 0.0) {
      throw new IllegalArgumentException("stepDistanceMeters must be finite and >= 0");
    }
    if (!Double.isFinite(impactAccelMpsSq) || impactAccelMpsSq < 0.0) {
      throw new IllegalArgumentException("impactAccelMpsSq must be finite and >= 0");
    }

    if (impactAccelMpsSq >= shockDropoutAccelMpsSq) {
      trackingHealthy = false;
    }

    accumulatedDistanceMeters += stepDistanceMeters;
    accumulatedDriftXMeters += stepDistanceMeters * translationalDriftRatio;
    accumulatedDriftYMeters += 0.5 * stepDistanceMeters * translationalDriftRatio;
    accumulatedYawDriftRad += stepDistanceMeters * yawDriftRadPerMeter;

    return new VioEstimate(
        trueXMeters + accumulatedDriftXMeters,
        trueYMeters + accumulatedDriftYMeters,
        trueYawRad + accumulatedYawDriftRad,
        accumulatedDistanceMeters,
        trackingHealthy);
  }

  /** Resets accumulated drift and restores healthy VIO tracking after external relocalization. */
  public void relocalize() {
    accumulatedDistanceMeters = 0.0;
    accumulatedDriftXMeters = 0.0;
    accumulatedDriftYMeters = 0.0;
    accumulatedYawDriftRad = 0.0;
    trackingHealthy = true;
  }
}
