// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import java.util.Objects;

/**
 * 2-RC Thevenin + Peukert State-of-Charge equivalent-circuit model of an FRC 12V 18Ah sealed
 * lead-acid (MK ES17-12) competition battery.
 *
 * <p>All three resistances rise as the pack empties, by {@code 1 + (m - 1) * (1 - SoC)^3} where
 * {@code m} is {@link LeadAcidBatteryPreset#emptyResistanceMultiplier()}. The curve is nearly flat
 * above half charge and steep near empty. Its shape is an engineering estimate, not a fit to
 * measured data.
 */
public final class LeadAcidBatteryModel {

  private static final double NOMINAL_CAPACITY_AH = 18.0;
  private static final double REFERENCE_RATE_AMPS = 0.9;
  private static final double PEUKERT_EXPONENT = 1.26;
  private static final double PACK_OCV_TEMPCO_V_PER_C = -0.018;
  private static final double RESISTANCE_COLD_COEFF_PER_C = 0.015;

  /** Default controller brownout threshold in volts, shared with {@code RobotSimulationConfig}. */
  public static final double DEFAULT_BROWNOUT_VOLTAGE_VOLTS = 6.8;

  private final LeadAcidBatteryPreset pack;
  private final double ambientTemperatureCelsius;

  private double stateOfCharge;
  private double fastPolarizationVolts;
  private double slowPolarizationVolts;
  private double terminalVoltageVolts;

  /**
   * Creates a configurable 2-RC Thevenin + Peukert SLA battery model with the default rise in
   * resistance at low charge.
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
    this(
        new LeadAcidBatteryPreset(
            "custom",
            baseInternalResistanceOhms,
            fastPolarizationOhms,
            fastTimeConstantSeconds,
            slowPolarizationOhms,
            slowTimeConstantSeconds,
            initialStateOfCharge,
            LeadAcidBatteryPreset.DEFAULT_EMPTY_RESISTANCE_MULTIPLIER),
        ambientTemperatureCelsius);
  }

  /**
   * Creates a battery model from a pack description.
   *
   * @param pack pack resistances, time constants and starting charge
   * @param ambientTemperatureCelsius battery temperature in degrees Celsius
   */
  public LeadAcidBatteryModel(
      final LeadAcidBatteryPreset pack, final double ambientTemperatureCelsius) {
    this.pack = Objects.requireNonNull(pack, "pack");
    if (!Double.isFinite(ambientTemperatureCelsius)) {
      throw new IllegalArgumentException("ambientTemperatureCelsius must be finite");
    }
    this.ambientTemperatureCelsius = ambientTemperatureCelsius;
    this.stateOfCharge = pack.initialStateOfCharge();
    this.terminalVoltageVolts = openCircuitVoltageVolts();
  }

  /**
   * Creates a fresh competition MK ES17-12 pack (16 mOhm R0, 100% SoC, 20 C).
   *
   * @return fresh competition battery model
   */
  public static LeadAcidBatteryModel freshCompetitionPack() {
    return new LeadAcidBatteryModel(LeadAcidBatteryPreset.FRESH, 20.0);
  }

  /**
   * Creates an aged competition MK ES17-12 pack (25 mOhm R0, 95% SoC, 20 C).
   *
   * @return aged competition battery model
   */
  public static LeadAcidBatteryModel agedCompetitionPack() {
    return new LeadAcidBatteryModel(LeadAcidBatteryPreset.AGED, 20.0);
  }

  /**
   * Evaluates the loaded terminal voltage that {@link #step(double, double)} would produce after
   * {@code dtSeconds} at {@code loadCurrentAmps} without mutating charge or polarization state.
   *
   * @param loadCurrentAmps total discharge current in amps (negative for regeneration)
   * @param dtSeconds fixed substep duration in seconds
   * @return predicted loaded terminal voltage in volts
   */
  public double previewTerminalVoltageVolts(final double loadCurrentAmps, final double dtSeconds) {
    if (!Double.isFinite(loadCurrentAmps) || !Double.isFinite(dtSeconds) || dtSeconds <= 0.0) {
      throw new IllegalArgumentException("Battery step inputs must be finite with dtSeconds > 0");
    }
    final double nextSoc = computeNextStateOfCharge(loadCurrentAmps, dtSeconds);
    final double chargeResistanceScale = chargeResistanceScaleAt(nextSoc);
    final double fastDecay = StrictMath.exp(-dtSeconds / pack.fastTimeConstantSeconds());
    final double nextFastPolarization =
        fastPolarizationVolts * fastDecay
            + loadCurrentAmps
                * pack.fastPolarizationOhms()
                * chargeResistanceScale
                * (1.0 - fastDecay);
    final double slowDecay = StrictMath.exp(-dtSeconds / pack.slowTimeConstantSeconds());
    final double nextSlowPolarization =
        slowPolarizationVolts * slowDecay
            + loadCurrentAmps
                * pack.slowPolarizationOhms()
                * chargeResistanceScale
                * (1.0 - slowDecay);
    final double tempResistanceScale =
        StrictMath.max(0.5, 1.0 + RESISTANCE_COLD_COEFF_PER_C * (20.0 - ambientTemperatureCelsius));
    final double effectiveR0 =
        pack.baseInternalResistanceOhms() * tempResistanceScale * chargeResistanceScale;
    return StrictMath.max(
        0.0,
        openCircuitVoltageAt(nextSoc)
            - loadCurrentAmps * effectiveR0
            - nextFastPolarization
            - nextSlowPolarization);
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

    stateOfCharge = computeNextStateOfCharge(loadCurrentAmps, dtSeconds);

    final double chargeResistanceScale = chargeResistanceScaleAt(stateOfCharge);
    final double fastDecay = StrictMath.exp(-dtSeconds / pack.fastTimeConstantSeconds());
    fastPolarizationVolts =
        fastPolarizationVolts * fastDecay
            + loadCurrentAmps
                * pack.fastPolarizationOhms()
                * chargeResistanceScale
                * (1.0 - fastDecay);

    final double slowDecay = StrictMath.exp(-dtSeconds / pack.slowTimeConstantSeconds());
    slowPolarizationVolts =
        slowPolarizationVolts * slowDecay
            + loadCurrentAmps
                * pack.slowPolarizationOhms()
                * chargeResistanceScale
                * (1.0 - slowDecay);

    final double tempResistanceScale =
        StrictMath.max(0.5, 1.0 + RESISTANCE_COLD_COEFF_PER_C * (20.0 - ambientTemperatureCelsius));
    final double effectiveR0 =
        pack.baseInternalResistanceOhms() * tempResistanceScale * chargeResistanceScale;

    terminalVoltageVolts =
        StrictMath.max(
            0.0,
            openCircuitVoltageAt(stateOfCharge)
                - loadCurrentAmps * effectiveR0
                - fastPolarizationVolts
                - slowPolarizationVolts);
    return terminalVoltageVolts;
  }

  private double computeNextStateOfCharge(final double loadCurrentAmps, final double dtSeconds) {
    if (loadCurrentAmps > 0.0) {
      // A power, written as exp and log because StrictMath.pow allocates on every call.
      final double peukertFactor =
          StrictMath.exp(
              (PEUKERT_EXPONENT - 1.0)
                  * StrictMath.log(StrictMath.max(loadCurrentAmps / REFERENCE_RATE_AMPS, 1.0)));
      final double deltaSoc =
          (loadCurrentAmps * peukertFactor * dtSeconds) / (3600.0 * NOMINAL_CAPACITY_AH);
      return StrictMath.max(0.0, stateOfCharge - deltaSoc);
    }
    if (loadCurrentAmps < 0.0) {
      final double regenSoc = (-loadCurrentAmps * dtSeconds) / (3600.0 * NOMINAL_CAPACITY_AH);
      return StrictMath.min(1.0, stateOfCharge + regenSoc);
    }
    return stateOfCharge;
  }

  private double chargeResistanceScaleAt(final double soc) {
    final double discharged = 1.0 - soc;
    return 1.0 + (pack.emptyResistanceMultiplier() - 1.0) * discharged * discharged * discharged;
  }

  /**
   * Returns resting open-circuit voltage at the current state of charge and ambient temperature.
   *
   * @return open-circuit voltage in volts
   */
  public double openCircuitVoltageVolts() {
    return openCircuitVoltageAt(stateOfCharge);
  }

  private double openCircuitVoltageAt(final double soc) {
    // Piecewise linear SLA OCV curve: 11.4 V @ 0%, 11.7 V @ 20%, 12.0 V @ 50%, 12.65 V @ 100%.
    final double baseOcv;
    if (soc >= 0.5) {
      baseOcv = 12.0 + (soc - 0.5) * (0.65 / 0.5);
    } else if (soc >= 0.2) {
      baseOcv = 11.7 + (soc - 0.2) * (0.30 / 0.3);
    } else {
      baseOcv = 11.4 + soc * (0.30 / 0.2);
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
   * Returns whether terminal voltage has dropped below {@link #DEFAULT_BROWNOUT_VOLTAGE_VOLTS}.
   *
   * @return {@code true} if browned out
   */
  public boolean isBrownedOut() {
    return isBrownedOut(DEFAULT_BROWNOUT_VOLTAGE_VOLTS);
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
}
