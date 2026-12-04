// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import java.util.Objects;

/**
 * Tier 5 sim-to-real telemetry parity evaluator computing RMSE, peak error, and mean bias against
 * logged hardware reference traces.
 */
public final class TelemetryParityEvaluator {

  private TelemetryParityEvaluator() {}

  /**
   * Quantitative parity metrics comparing a simulated channel against logged hardware ground truth.
   *
   * @param sampleCount number of aligned samples evaluated
   * @param rmse root-mean-square error in channel native units
   * @param maxAbsError maximum absolute sample error in channel native units
   * @param meanBias signed mean error {@code mean(simulated - hardware)}
   * @param withinTolerance whether both RMSE and peak error satisfy acceptance bounds
   */
  public record ParityReport(
      int sampleCount, double rmse, double maxAbsError, double meanBias, boolean withinTolerance) {}

  /**
   * Evaluates RMSE, max absolute error, and bias between simulated and hardware telemetry arrays.
   *
   * @param simulated simulated telemetry trace
   * @param hardware logged real-robot reference trace
   * @param maxAllowedRmse maximum acceptable RMSE threshold
   * @param maxAllowedPeakError maximum acceptable peak absolute error threshold
   * @return quantitative parity evaluation report
   */
  public static ParityReport evaluate(
      final double[] simulated,
      final double[] hardware,
      final double maxAllowedRmse,
      final double maxAllowedPeakError) {
    Objects.requireNonNull(simulated, "simulated must not be null");
    Objects.requireNonNull(hardware, "hardware must not be null");
    if (simulated.length == 0 || simulated.length != hardware.length) {
      throw new IllegalArgumentException("Telemetry series must be non-empty and equal length");
    }
    if (!Double.isFinite(maxAllowedRmse)
        || maxAllowedRmse < 0.0
        || !Double.isFinite(maxAllowedPeakError)
        || maxAllowedPeakError < 0.0) {
      throw new IllegalArgumentException("Tolerance bounds must be finite and >= 0");
    }

    double sumSq = 0.0;
    double sumErr = 0.0;
    double maxAbs = 0.0;
    for (int i = 0; i < simulated.length; i++) {
      double sim = simulated[i];
      double hw = hardware[i];
      if (!Double.isFinite(sim) || !Double.isFinite(hw)) {
        throw new IllegalArgumentException("Telemetry samples must be finite at index " + i);
      }
      double err = sim - hw;
      sumErr += err;
      sumSq += err * err;
      double absErr = Math.abs(err);
      if (absErr > maxAbs) {
        maxAbs = absErr;
      }
    }

    double rmse = Math.sqrt(sumSq / simulated.length);
    double bias = sumErr / simulated.length;
    boolean pass = rmse <= maxAllowedRmse && maxAbs <= maxAllowedPeakError;
    return new ParityReport(simulated.length, rmse, maxAbs, bias, pass);
  }
}
