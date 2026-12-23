// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import java.util.List;
import java.util.Objects;

/**
 * Feedforward calibrator fitting {@code V = kS * sgn(w) + kV * w + kA * alpha} to timestamped
 * samples with ordinary least squares, and reporting RMSE and {@code R^2}.
 *
 * <p>It does not read {@code .wpilog} files. Export the voltage and velocity from your log first,
 * and pass them in as a list of {@link SysIdSample}.
 *
 * @deprecated Use {@link SysIdFeedforwardFitter}. The calculation is the same, and the name no
 *     longer suggests that it opens log files.
 */
@Deprecated
public final class WpilogSysIdCalibrator {

  /**
   * Single timestamped SysId sample.
   *
   * @param timestampSeconds monotonic sample timestamp in seconds
   * @param voltageVolts applied motor voltage in volts
   * @param velocityRadPerSec measured mechanism velocity in rad/s (or m/s)
   */
  public record SysIdSample(
      double timestampSeconds, double voltageVolts, double velocityRadPerSec) {

    /** Validates finite sample values. */
    public SysIdSample {
      if (!Double.isFinite(timestampSeconds)
          || !Double.isFinite(voltageVolts)
          || !Double.isFinite(velocityRadPerSec)) {
        throw new IllegalArgumentException("SysIdSample fields must be finite");
      }
    }
  }

  /**
   * Calibrated feedforward gains and fit quality metrics.
   *
   * @param kSVolts static friction voltage intercept
   * @param kVVoltsPerUnitVel velocity gain
   * @param kAVoltsPerUnitAccel acceleration gain
   * @param rmseVolts root-mean-square voltage prediction error in volts
   * @param rSquared coefficient of determination {@code R^2}
   * @param sampleCount number of moving samples included in the regression
   */
  public record SysIdCalibrationResult(
      double kSVolts,
      double kVVoltsPerUnitVel,
      double kAVoltsPerUnitAccel,
      double rmseVolts,
      double rSquared,
      int sampleCount) {}

  private WpilogSysIdCalibrator() {}

  /**
   * Fits {@code (kS, kV, kA)} from ordered SysId samples with {@link
   * SysIdFeedforwardFitter#fitFeedforward}.
   *
   * @param samples chronologically ordered telemetry samples (at least 5)
   * @return calibrated gains with RMSE and {@code R^2}
   */
  public static SysIdCalibrationResult fitFeedforward(final List<SysIdSample> samples) {
    Objects.requireNonNull(samples, "samples must not be null");
    SysIdFeedforwardFitter.FeedforwardFit fit =
        SysIdFeedforwardFitter.fitFeedforward(
            samples.stream()
                .map(
                    sample ->
                        new SysIdFeedforwardFitter.Sample(
                            sample.timestampSeconds(),
                            sample.voltageVolts(),
                            sample.velocityRadPerSec()))
                .toList());
    return new SysIdCalibrationResult(
        fit.kSVolts(),
        fit.kVVoltsPerUnitVelocity(),
        fit.kAVoltsPerUnitAcceleration(),
        fit.rmseVolts(),
        fit.rSquared(),
        fit.sampleCount());
  }
}
