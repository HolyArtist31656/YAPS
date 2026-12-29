// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import java.util.Objects;

/**
 * Immutable description of an FRC 12 V 18 Ah sealed lead-acid pack, used to create {@link
 * LeadAcidBatteryModel} instances.
 *
 * <p>{@link #COMPETITION} is fitted to the logged voltage and motor currents of real matches of one
 * FRC team. The other values are engineering estimates. For comparison, WPILib's {@code BatterySim}
 * assumes a flat 20 mOhm and says most batteries are at or below that.
 *
 * @param name descriptive pack identifier
 * @param baseInternalResistanceOhms instantaneous ohmic resistance R0 (pack and SB50) at full
 *     charge in ohms
 * @param fastPolarizationOhms fast activation RC resistance R1 at full charge in ohms
 * @param fastTimeConstantSeconds fast RC time constant in seconds
 * @param slowPolarizationOhms slow concentration RC resistance R2 at full charge in ohms
 * @param slowTimeConstantSeconds slow RC time constant in seconds
 * @param initialStateOfCharge starting state of charge in {@code [0, 1]}
 * @param emptyResistanceMultiplier resistance of an empty pack relative to a full one; {@code 1.0}
 *     keeps resistance constant
 */
public record LeadAcidBatteryPreset(
    String name,
    double baseInternalResistanceOhms,
    double fastPolarizationOhms,
    double fastTimeConstantSeconds,
    double slowPolarizationOhms,
    double slowTimeConstantSeconds,
    double initialStateOfCharge,
    double emptyResistanceMultiplier) {

  /** Default resistance of an empty pack relative to a full one. Engineering estimate. */
  public static final double DEFAULT_EMPTY_RESISTANCE_MULTIPLIER = 2.0;

  /** Default competition pack: 15 mOhm R0, about 18 mOhm effective after a 2 s load. */
  public static final LeadAcidBatteryPreset COMPETITION =
      new LeadAcidBatteryPreset(
          "competition", 0.015, 0.005, 2.5, 0.001, 45.0, 1.0, DEFAULT_EMPTY_RESISTANCE_MULTIPLIER);

  /** Fresh MK ES17-12 pack: 16 mOhm R0 with less polarization than {@link #COMPETITION}. */
  public static final LeadAcidBatteryPreset FRESH =
      new LeadAcidBatteryPreset(
          "fresh", 0.016, 0.004, 1.0, 0.0005, 60.0, 1.0, DEFAULT_EMPTY_RESISTANCE_MULTIPLIER);

  /** Aged MK ES17-12 pack: 25 mOhm R0, starting at 95% charge. */
  public static final LeadAcidBatteryPreset AGED =
      new LeadAcidBatteryPreset(
          "aged", 0.025, 0.006, 1.0, 0.00075, 60.0, 0.95, DEFAULT_EMPTY_RESISTANCE_MULTIPLIER);

  /** Validates all pack parameters fail-closed. */
  public LeadAcidBatteryPreset {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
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
    if (!Double.isFinite(emptyResistanceMultiplier) || emptyResistanceMultiplier < 1.0) {
      throw new IllegalArgumentException("emptyResistanceMultiplier must be finite and >= 1");
    }
  }

  /**
   * Returns this pack with a different starting charge.
   *
   * @param stateOfCharge starting state of charge in {@code [0, 1]}
   * @return copy of this preset
   */
  public LeadAcidBatteryPreset withInitialStateOfCharge(final double stateOfCharge) {
    return new LeadAcidBatteryPreset(
        name,
        baseInternalResistanceOhms,
        fastPolarizationOhms,
        fastTimeConstantSeconds,
        slowPolarizationOhms,
        slowTimeConstantSeconds,
        stateOfCharge,
        emptyResistanceMultiplier);
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
