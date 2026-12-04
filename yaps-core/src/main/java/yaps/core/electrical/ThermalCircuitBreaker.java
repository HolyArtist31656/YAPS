// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

/**
 * Stateful bimetallic thermal circuit breaker calibrated to SAE J553 trip bands (Snap Action VB3 /
 * REV ATO Type I auto-resetting branch breakers and 120 A manual-reset main breaker).
 */
public final class ThermalCircuitBreaker {

  private static final double DEFAULT_THERMAL_TIME_CONSTANT_SECONDS = 8.5;
  private static final double MAIN_BREAKER_RATING_AMPS = 120.0;
  private static final double HOLD_MARGIN = 1.05;
  private static final double AUTO_RESET_THRESHOLD = 0.45;

  private final double ratedCurrentAmps;
  private final double thermalTimeConstantSeconds;
  private final boolean autoResetting;

  private double normalizedThermalEnergy;
  private boolean tripped;

  /**
   * Creates a thermal circuit breaker with the given current rating and reset behavior.
   *
   * @param ratedCurrentAmps continuous rated current in amps (for example, 20, 30, 40, or 120 A)
   * @param thermalTimeConstantSeconds bimetallic thermal time constant in seconds
   * @param autoResetting {@code true} for Type I PDH branch breakers, {@code false} for 120 A main
   */
  public ThermalCircuitBreaker(
      final double ratedCurrentAmps,
      final double thermalTimeConstantSeconds,
      final boolean autoResetting) {
    if (!Double.isFinite(ratedCurrentAmps) || ratedCurrentAmps <= 0.0) {
      throw new IllegalArgumentException("ratedCurrentAmps must be finite and positive");
    }
    if (!Double.isFinite(thermalTimeConstantSeconds) || thermalTimeConstantSeconds <= 0.0) {
      throw new IllegalArgumentException("thermalTimeConstantSeconds must be finite and positive");
    }
    this.ratedCurrentAmps = ratedCurrentAmps;
    this.thermalTimeConstantSeconds = thermalTimeConstantSeconds;
    this.autoResetting = autoResetting;
  }

  /**
   * Creates a standard Type I auto-resetting PDH branch breaker (20 A, 30 A, or 40 A).
   *
   * @param ratedCurrentAmps breaker rating in amps
   * @return auto-resetting branch breaker
   */
  public static ThermalCircuitBreaker branchBreaker(final double ratedCurrentAmps) {
    return new ThermalCircuitBreaker(ratedCurrentAmps, DEFAULT_THERMAL_TIME_CONSTANT_SECONDS, true);
  }

  /**
   * Creates a manual-reset 120 A main robot circuit breaker.
   *
   * @return 120 A main breaker
   */
  public static ThermalCircuitBreaker mainBreaker() {
    return new ThermalCircuitBreaker(
        MAIN_BREAKER_RATING_AMPS, DEFAULT_THERMAL_TIME_CONSTANT_SECONDS, false);
  }

  /**
   * Advances bimetallic heating/cooling by {@code dtSeconds} and returns whether the circuit is
   * closed and conducting.
   *
   * @param channelCurrentAmps instantaneous channel current magnitude in amps
   * @param dtSeconds fixed substep duration in seconds
   * @return {@code true} if closed (conducting), {@code false} if tripped open
   */
  public boolean step(final double channelCurrentAmps, final double dtSeconds) {
    if (!Double.isFinite(channelCurrentAmps) || !Double.isFinite(dtSeconds) || dtSeconds <= 0.0) {
      throw new IllegalArgumentException("Breaker step inputs must be finite with dtSeconds > 0");
    }
    final double effectiveCurrent = tripped ? 0.0 : StrictMath.abs(channelCurrentAmps);
    final double normalizedRatio = effectiveCurrent / ratedCurrentAmps;
    final double heatingTerm = normalizedRatio * normalizedRatio;
    final double coolingCoeff = HOLD_MARGIN * HOLD_MARGIN;

    final double dEnergy =
        (heatingTerm - coolingCoeff * normalizedThermalEnergy) / thermalTimeConstantSeconds;
    normalizedThermalEnergy = StrictMath.max(0.0, normalizedThermalEnergy + dEnergy * dtSeconds);

    if (!tripped && normalizedThermalEnergy >= 1.0) {
      tripped = true;
    } else if (tripped && autoResetting && normalizedThermalEnergy <= AUTO_RESET_THRESHOLD) {
      tripped = false;
    }
    return !tripped;
  }

  /** Manually resets a tripped breaker (required for the 120 A main breaker). */
  public void manualReset() {
    tripped = false;
    normalizedThermalEnergy = 0.0;
  }

  /**
   * Returns whether this breaker is currently tripped open.
   *
   * @return {@code true} if tripped
   */
  public boolean isTripped() {
    return tripped;
  }

  /**
   * Returns the normalized bimetallic thermal state in {@code [0, 1+]}.
   *
   * @return normalized thermal energy
   */
  public double normalizedThermalEnergy() {
    return normalizedThermalEnergy;
  }
}
