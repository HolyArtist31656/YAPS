// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import java.util.List;
import java.util.Objects;

/**
 * Finds the feedforward gains {@code kS}, {@code kV} and {@code kA} that match measured data best.
 *
 * <p>It fits {@code V = kS * sgn(v) + kV * v + kA * a} with ordinary least squares.
 *
 * <p>It does not read {@code .wpilog} files. Export the voltage and the velocity from your log
 * first, and pass them in as a list of {@link Sample}.
 */
public final class SysIdFeedforwardFitter {

  /**
   * One measurement.
   *
   * @param timestampSeconds time of the measurement
   * @param voltageVolts voltage applied to the motor
   * @param velocityUnitsPerSecond velocity of the mechanism, for example in rad/s or m/s
   */
  public record Sample(
      double timestampSeconds, double voltageVolts, double velocityUnitsPerSecond) {

    /** Validates finite sample values. */
    public Sample {
      if (!Double.isFinite(timestampSeconds)
          || !Double.isFinite(voltageVolts)
          || !Double.isFinite(velocityUnitsPerSecond)) {
        throw new IllegalArgumentException("Sample fields must be finite");
      }
    }
  }

  /**
   * Gains in the units of the samples, and how well they fit.
   *
   * @param kSVolts voltage that overcomes static friction
   * @param kVVoltsPerUnitVelocity voltage per unit of velocity
   * @param kAVoltsPerUnitAcceleration voltage per unit of acceleration
   * @param rmseVolts root mean square of the voltage error
   * @param rSquared {@code R^2} of the fit, 1 for a perfect one
   * @param sampleCount number of samples used, without those at standstill
   */
  public record FeedforwardFit(
      double kSVolts,
      double kVVoltsPerUnitVelocity,
      double kAVoltsPerUnitAcceleration,
      double rmseVolts,
      double rSquared,
      int sampleCount) {}

  private static final double MIN_MOVING_VELOCITY = 1e-3;

  private SysIdFeedforwardFitter() {}

  /**
   * Fits the gains. The acceleration comes from the samples before and after each one.
   *
   * @param samples at least 5 samples in the order of their time
   * @return gains and quality of the fit
   * @throws IllegalArgumentException if there are too few samples, or if they do not vary enough to
   *     tell the gains apart
   */
  public static FeedforwardFit fitFeedforward(final List<Sample> samples) {
    Objects.requireNonNull(samples, "samples must not be null");
    if (samples.size() < 5) {
      throw new IllegalArgumentException("At least 5 SysId samples are required");
    }

    double[][] xtx = new double[3][3];
    double[] xty = new double[3];
    int used = 0;

    for (int i = 1; i < samples.size() - 1; i++) {
      Sample prev = samples.get(i - 1);
      Sample cur = samples.get(i);
      Sample next = samples.get(i + 1);
      double dt = next.timestampSeconds() - prev.timestampSeconds();
      if (dt <= 1e-6 || Math.abs(cur.velocityUnitsPerSecond()) < MIN_MOVING_VELOCITY) {
        continue;
      }
      double accel = (next.velocityUnitsPerSecond() - prev.velocityUnitsPerSecond()) / dt;
      double sgn = Math.signum(cur.velocityUnitsPerSecond());
      double[] row = {sgn, cur.velocityUnitsPerSecond(), accel};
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
      Sample cur = samples.get(i);
      double dt = samples.get(i + 1).timestampSeconds() - samples.get(i - 1).timestampSeconds();
      if (dt > 1e-6 && Math.abs(cur.velocityUnitsPerSecond()) >= MIN_MOVING_VELOCITY) {
        sumY += cur.voltageVolts();
      }
    }
    double meanY = sumY / used;

    double ssRes = 0.0;
    double ssTot = 0.0;
    for (int i = 1; i < samples.size() - 1; i++) {
      Sample prev = samples.get(i - 1);
      Sample cur = samples.get(i);
      Sample next = samples.get(i + 1);
      double dt = next.timestampSeconds() - prev.timestampSeconds();
      if (dt <= 1e-6 || Math.abs(cur.velocityUnitsPerSecond()) < MIN_MOVING_VELOCITY) {
        continue;
      }
      double accel = (next.velocityUnitsPerSecond() - prev.velocityUnitsPerSecond()) / dt;
      double pred =
          kS * Math.signum(cur.velocityUnitsPerSecond())
              + kV * cur.velocityUnitsPerSecond()
              + kA * accel;
      double err = cur.voltageVolts() - pred;
      ssRes += err * err;
      double diff = cur.voltageVolts() - meanY;
      ssTot += diff * diff;
    }

    double rmse = Math.sqrt(ssRes / used);
    double r2 = ssTot > 1e-12 ? (1.0 - (ssRes / ssTot)) : 1.0;
    return new FeedforwardFit(kS, kV, kA, rmse, r2, used);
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
