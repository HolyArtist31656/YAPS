// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

/**
 * 2-RC Thevenin + Peukert State-of-Charge equivalent-circuit model of an FRC 12V 18Ah sealed
 * lead-acid (MK ES17-12) competition battery.
 */
public final class LeadAcidBatteryModel {

  private static final double NOMINAL_CAPACITY_AH = 18.0;
  private static final double REFERENCE_RATE_AMPS = 0.9;
  private static final double PEUKERT_EXPONENT = 1.26;
  private static final double PACK_OCV_TEMPCO_V_PER_C = -0.018;
  private static final double RESISTANCE_COLD_COEFF_PER_C = 0.015;
  private static final double DEFAULT_BROWNOUT_VOLTS = 6.3;

  private final double baseInternalResistanceOhms;
  private final double fastPolarizationOhms;
  private final double fastTimeConstantSeconds;
  private final double slowPolarizationOhms;
  private final double slowTimeConstantSeconds;
  private final double ambientTemperatureCelsius;

  private double stateOfCharge;
  private double fastPolarizationVolts;
  private double slowPolarizationVolts;
  private double terminalVoltageVolts;

  /**
   * Creates a configurable 2-RC Thevenin + Peukert SLA battery model.
   *
   * @param baseInternalResistanceOhms instantaneous ohmic resistance R0 (pack + SB50) in ohms
   * @param fastPolarizationOhms fast activation RC resistance R1 in ohms
   * @param fastTimeConstantSeconds fast RC time constant tau1 in seconds
   * @param slowPolarizationOhms slow concentration RC resistance R2 in ohms
   * @param slowTimeConstantSeconds slow RC time constant tau2 in seconds
   * @param initialStateOfCharge starting state of charge in {@code [0, 1]}
   * @param ambientTemperatureCelsius battery temperature in degrees Celsius
   */
  public LeadAcidBatteryModel(
      final double baseInternalResistanceOhms,
      final double fastPolarizationOhms,
      final double fastTimeConstantSeconds,
      final double slowPolarizationOhms,
      final double slowTimeConstantSeconds,
      final double initialStateOfCharge,
      final double ambientTemperatureCelsius) {
    requirePositive("baseInternalResistanceOhms", baseInternalResistanceOhms);
    requirePositive("fastPolarizationOhms", fastPolarizationOhms);
    requirePositive("fastTimeConstantSeconds", fastTimeConstantSeconds);
    requirePositive("slowPolarizationOhms", slowPolarizationOhms);
    requirePositive("slowTimeConstantSeconds", slowTimeConstantSeconds);
    if (!Double.isFinite(initialStateOfCharge)
        || initialStateOfCharge < 0.0
        || initialStateOfCharge > 1.0) {
      throw new IllegalArgumentException("initialStateOfCharge must be finite in [0, 1]");
    }
    if (!Double.isFinite(ambientTemperatureCelsius)) {
      throw new IllegalArgumentException("ambientTemperatureCelsius must be finite");
    }
    this.baseInternalResistanceOhms = baseInternalResistanceOhms;
    this.fastPolarizationOhms = fastPolarizationOhms;
    this.fastTimeConstantSeconds = fastTimeConstantSeconds;
    this.slowPolarizationOhms = slowPolarizationOhms;
    this.slowTimeConstantSeconds = slowTimeConstantSeconds;
    this.ambientTemperatureCelsius = ambientTemperatureCelsius;
    this.stateOfCharge = initialStateOfCharge;
    this.terminalVoltageVolts = openCircuitVoltageVolts();
  }

  /**
   * Creates a fresh competition MK ES17-12 pack (16 mOhm R0, 100% SoC, 20 C).
   *
   * @return fresh competition battery model
   */
  public static LeadAcidBatteryModel freshCompetitionPack() {
    return new LeadAcidBatteryModel(0.016, 0.004, 1.0, 0.006, 60.0, 1.0, 20.0);
  }

  /**
   * Creates an aged competition MK ES17-12 pack (25 mOhm R0, 95% SoC, 20 C).
   *
   * @return aged competition battery model
   */
  public static LeadAcidBatteryModel agedCompetitionPack() {
    return new LeadAcidBatteryModel(0.025, 0.006, 1.0, 0.009, 60.0, 0.95, 20.0);
  }

  /**
   * Advances the battery electrical state by {@code dtSeconds} under total bus load current.
   *
   * @param loadCurrentAmps total discharge current in amps (negative for regeneration)
   * @param dtSeconds fixed substep duration in seconds
   * @return loaded terminal voltage in volts
   */
  public double step(final double loadCurrentAmps, final double dtSeconds) {
    if (!Double.isFinite(loadCurrentAmps) || !Double.isFinite(dtSeconds) || dtSeconds <= 0.0) {
      throw new IllegalArgumentException("Battery step inputs must be finite with dtSeconds > 0");
    }

    if (loadCurrentAmps > 0.0) {
      final double peukertFactor =
          StrictMath.pow(
              StrictMath.max(loadCurrentAmps / REFERENCE_RATE_AMPS, 1.0), PEUKERT_EXPONENT - 1.0);
      final double deltaSoc =
          (loadCurrentAmps * peukertFactor * dtSeconds) / (3600.0 * NOMINAL_CAPACITY_AH);
      stateOfCharge = StrictMath.max(0.0, stateOfCharge - deltaSoc);
    } else if (loadCurrentAmps < 0.0) {
      final double regenSoc = (-loadCurrentAmps * dtSeconds) / (3600.0 * NOMINAL_CAPACITY_AH);
      stateOfCharge = StrictMath.min(1.0, stateOfCharge + regenSoc);
    }

    final double fastDecay = StrictMath.exp(-dtSeconds / fastTimeConstantSeconds);
    fastPolarizationVolts =
        fastPolarizationVolts * fastDecay
            + loadCurrentAmps * fastPolarizationOhms * (1.0 - fastDecay);

    final double slowDecay = StrictMath.exp(-dtSeconds / slowTimeConstantSeconds);
    slowPolarizationVolts =
        slowPolarizationVolts * slowDecay
            + loadCurrentAmps * slowPolarizationOhms * (1.0 - slowDecay);

    final double tempResistanceScale =
        StrictMath.max(0.5, 1.0 + RESISTANCE_COLD_COEFF_PER_C * (20.0 - ambientTemperatureCelsius));
    final double effectiveR0 = baseInternalResistanceOhms * tempResistanceScale;

    terminalVoltageVolts =
        StrictMath.max(
            0.0,
            openCircuitVoltageVolts()
                - loadCurrentAmps * effectiveR0
                - fastPolarizationVolts
                - slowPolarizationVolts);
    return terminalVoltageVolts;
  }

  /**
   * Returns resting open-circuit voltage at the current state of charge and ambient temperature.
   *
   * @return open-circuit voltage in volts
   */
  public double openCircuitVoltageVolts() {
    // Piecewise linear SLA OCV curve: 11.4 V @ 0%, 11.7 V @ 20%, 12.0 V @ 50%, 12.65 V @ 100%.
    final double baseOcv;
    if (stateOfCharge >= 0.5) {
      baseOcv = 12.0 + (stateOfCharge - 0.5) * (0.65 / 0.5);
    } else if (stateOfCharge >= 0.2) {
      baseOcv = 11.7 + (stateOfCharge - 0.2) * (0.30 / 0.3);
    } else {
      baseOcv = 11.4 + stateOfCharge * (0.30 / 0.2);
    }
    return baseOcv + PACK_OCV_TEMPCO_V_PER_C * (ambientTemperatureCelsius - 20.0);
  }

  /**
   * Returns the most recently computed loaded terminal voltage in volts.
   *
   * @return terminal voltage in volts
   */
  public double terminalVoltageVolts() {
    return terminalVoltageVolts;
  }

  /**
   * Returns the remaining state of charge in {@code [0, 1]}.
   *
   * @return state of charge fraction
   */
  public double stateOfCharge() {
    return stateOfCharge;
  }

  /**
   * Returns whether terminal voltage has dropped below the default 6.3 V Stage 2 brownout cutoff.
   *
   * @return {@code true} if browned out
   */
  public boolean isBrownedOut() {
    return isBrownedOut(DEFAULT_BROWNOUT_VOLTS);
  }

  /**
   * Returns whether terminal voltage has dropped below a custom controller brownout threshold.
   *
   * @param thresholdVolts controller brownout voltage in volts
   * @return {@code true} if browned out
   */
  public boolean isBrownedOut(final double thresholdVolts) {
    return terminalVoltageVolts < thresholdVolts;
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
