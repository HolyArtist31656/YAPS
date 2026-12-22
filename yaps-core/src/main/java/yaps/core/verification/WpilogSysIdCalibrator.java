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
 */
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

  private static final double MIN_MOVING_VELOCITY = 1e-3;

  private WpilogSysIdCalibrator() {}

  /**
   * Fits {@code (kS, kV, kA)} from ordered SysId samples using central-difference acceleration and
   * 3x3 normal-equation Gaussian elimination with partial pivoting.
   *
   * @param samples chronologically ordered telemetry samples (at least 5)
   * @return calibrated gains with RMSE and {@code R^2}
   */
  public static SysIdCalibrationResult fitFeedforward(final List<SysIdSample> samples) {
    Objects.requireNonNull(samples, "samples must not be null");
    if (samples.size() < 5) {
      throw new IllegalArgumentException("At least 5 SysId samples are required");
    }

    double[][] xtx = new double[3][3];
    double[] xty = new double[3];
    int used = 0;

    for (int i = 1; i < samples.size() - 1; i++) {
      SysIdSample prev = samples.get(i - 1);
      SysIdSample cur = samples.get(i);
      SysIdSample next = samples.get(i + 1);
      double dt = next.timestampSeconds() - prev.timestampSeconds();
      if (dt <= 1e-6 || Math.abs(cur.velocityRadPerSec()) < MIN_MOVING_VELOCITY) {
        continue;
      }
      double accel = (next.velocityRadPerSec() - prev.velocityRadPerSec()) / dt;
      double sgn = Math.signum(cur.velocityRadPerSec());
      double[] row = {sgn, cur.velocityRadPerSec(), accel};
      double y = cur.voltageVolts();
      for (int r = 0; r < 3; r++) {
        xty[r] += row[r] * y;
        for (int c = 0; c < 3; c++) {
          xtx[r][c] += row[r] * row[c];
        }
      }
      used++;
    }

    if (used < 3) {
      throw new IllegalArgumentException("Insufficient moving samples for 3-parameter SysId fit");
    }

    double[] theta = solve3x3(xtx, xty);
    double kS = theta[0];
    double kV = theta[1];
    double kA = theta[2];

    double sumY = 0.0;
    for (int i = 1; i < samples.size() - 1; i++) {
      SysIdSample cur = samples.get(i);
      double dt = samples.get(i + 1).timestampSeconds() - samples.get(i - 1).timestampSeconds();
      if (dt > 1e-6 && Math.abs(cur.velocityRadPerSec()) >= MIN_MOVING_VELOCITY) {
        sumY += cur.voltageVolts();
      }
    }
    double meanY = sumY / used;

    double ssRes = 0.0;
    double ssTot = 0.0;
    for (int i = 1; i < samples.size() - 1; i++) {
      SysIdSample prev = samples.get(i - 1);
      SysIdSample cur = samples.get(i);
      SysIdSample next = samples.get(i + 1);
      double dt = next.timestampSeconds() - prev.timestampSeconds();
      if (dt <= 1e-6 || Math.abs(cur.velocityRadPerSec()) < MIN_MOVING_VELOCITY) {
        continue;
      }
      double accel = (next.velocityRadPerSec() - prev.velocityRadPerSec()) / dt;
      double pred =
          kS * Math.signum(cur.velocityRadPerSec()) + kV * cur.velocityRadPerSec() + kA * accel;
      double err = cur.voltageVolts() - pred;
      ssRes += err * err;
      double diff = cur.voltageVolts() - meanY;
      ssTot += diff * diff;
    }

    double rmse = Math.sqrt(ssRes / used);
    double r2 = ssTot > 1e-12 ? (1.0 - (ssRes / ssTot)) : 1.0;
    return new SysIdCalibrationResult(kS, kV, kA, rmse, r2, used);
  }

  private static double[] solve3x3(final double[][] aIn, final double[] bIn) {
    double[][] a = {aIn[0].clone(), aIn[1].clone(), aIn[2].clone()};
    double[] b = bIn.clone();
    for (int col = 0; col < 3; col++) {
      int pivot = col;
      for (int row = col + 1; row < 3; row++) {
        if (Math.abs(a[row][col]) > Math.abs(a[pivot][col])) {
          pivot = row;
        }
      }
      if (Math.abs(a[pivot][col]) < 1e-12) {
        throw new IllegalArgumentException(
            "Singular SysId design matrix (insufficient excitation)");
      }
      double[] tmpRow = a[col];
      a[col] = a[pivot];
      a[pivot] = tmpRow;
      double tmpB = b[col];
      b[col] = b[pivot];
      b[pivot] = tmpB;
      for (int row = col + 1; row < 3; row++) {
        double factor = a[row][col] / a[col][col];
        b[row] -= factor * b[col];
        for (int k = col; k < 3; k++) {
          a[row][k] -= factor * a[col][k];
        }
      }
    }
    double[] x = new double[3];
    for (int row = 2; row >= 0; row--) {
      double sum = b[row];
      for (int k = row + 1; k < 3; k++) {
        sum -= a[row][k] * x[k];
      }
      x[row] = sum / a[row][row];
    }
    return x;
  }
}
