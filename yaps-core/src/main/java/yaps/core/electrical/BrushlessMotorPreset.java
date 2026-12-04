// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import java.util.Objects;

/**
 * Verified 12.0 V nominal brushless DC motor electromechanical and lumped 2-node thermal constants
 * for competition FRC actuators.
 *
 * @param name descriptive motor identifier
 * @param nominalVoltageVolts datasheet test voltage (12.0 V)
 * @param freeSpeedRpm unloaded free speed in RPM
 * @param freeCurrentAmps unloaded free current in amps
 * @param stallTorqueNm peak stall torque in N*m
 * @param stallCurrentAmps peak stall current in amps
 * @param windingThermalCapJPerK copper winding thermal capacitance in J/K
 * @param housingThermalCapJPerK aluminum housing thermal capacitance in J/K
 * @param windingToHousingOhmsThermal thermal resistance from winding to housing in K/W
 * @param housingToAmbientOhmsThermal thermal resistance from housing to ambient air in K/W
 */
public record BrushlessMotorPreset(
    String name,
    double nominalVoltageVolts,
    double freeSpeedRpm,
    double freeCurrentAmps,
    double stallTorqueNm,
    double stallCurrentAmps,
    double windingThermalCapJPerK,
    double housingThermalCapJPerK,
    double windingToHousingOhmsThermal,
    double housingToAmbientOhmsThermal) {

  private static final double COPPER_TEMP_COEFF_PER_C = 0.00393;

  /** WCP/CTRE Kraken X60 in standard trapezoidal commutation (12 V). */
  public static final BrushlessMotorPreset KRAKEN_X60_TRAPEZOIDAL =
      new BrushlessMotorPreset(
          "kraken_x60_trapezoidal", 12.0, 6000.0, 2.0, 7.09, 366.0, 48.0, 240.0, 1.0, 3.2);

  /** WCP/CTRE Kraken X60 in Field-Oriented Control (FOC) commutation (12 V). */
  public static final BrushlessMotorPreset KRAKEN_X60_FOC =
      new BrushlessMotorPreset(
          "kraken_x60_foc", 12.0, 5800.0, 2.0, 9.37, 483.0, 48.0, 240.0, 1.0, 3.2);

  /** WCP/CTRE Kraken X44 in trapezoidal commutation (12 V). */
  public static final BrushlessMotorPreset KRAKEN_X44_TRAPEZOIDAL =
      new BrushlessMotorPreset(
          "kraken_x44_trapezoidal", 12.0, 7758.0, 3.0, 4.11, 279.0, 36.0, 180.0, 1.2, 3.8);

  /** WCP/CTRE Kraken X44 in FOC commutation (12 V). */
  public static final BrushlessMotorPreset KRAKEN_X44_FOC =
      new BrushlessMotorPreset(
          "kraken_x44_foc", 12.0, 7368.0, 3.0, 5.01, 329.0, 36.0, 180.0, 1.2, 3.8);

  /** REV Robotics NEO Vortex brushless motor (12 V). */
  public static final BrushlessMotorPreset NEO_VORTEX =
      new BrushlessMotorPreset(
          "neo_vortex", 12.0, 6784.0, 3.6, 3.60, 211.0, 42.0, 210.0, 1.1, 3.5);

  /** REV Robotics NEO 1.1 brushless motor (12 V). */
  public static final BrushlessMotorPreset NEO =
      new BrushlessMotorPreset("neo", 12.0, 5676.0, 1.8, 2.60, 105.0, 38.0, 190.0, 1.2, 3.8);

  /** CTRE Falcon 500 in trapezoidal commutation (12 V). */
  public static final BrushlessMotorPreset FALCON_500_TRAPEZOIDAL =
      new BrushlessMotorPreset(
          "falcon_500_trapezoidal", 12.0, 6380.0, 1.5, 4.69, 257.0, 45.0, 220.0, 1.1, 3.4);

  /** CTRE Falcon 500 in FOC commutation (12 V). */
  public static final BrushlessMotorPreset FALCON_500_FOC =
      new BrushlessMotorPreset(
          "falcon_500_foc", 12.0, 6080.0, 1.5, 5.84, 304.0, 45.0, 220.0, 1.1, 3.4);

  /** Validates motor parameters fail-closed. */
  public BrushlessMotorPreset {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    requirePositive("nominalVoltageVolts", nominalVoltageVolts);
    requirePositive("freeSpeedRpm", freeSpeedRpm);
    requirePositive("freeCurrentAmps", freeCurrentAmps);
    requirePositive("stallTorqueNm", stallTorqueNm);
    requirePositive("stallCurrentAmps", stallCurrentAmps);
    requirePositive("windingThermalCapJPerK", windingThermalCapJPerK);
    requirePositive("housingThermalCapJPerK", housingThermalCapJPerK);
    requirePositive("windingToHousingOhmsThermal", windingToHousingOhmsThermal);
    requirePositive("housingToAmbientOhmsThermal", housingToAmbientOhmsThermal);
  }

  /**
   * Computes nominal phase resistance at 25 degrees Celsius in ohms.
   *
   * @return resistance in ohms
   */
  public double nominalResistanceOhms() {
    return nominalVoltageVolts / stallCurrentAmps;
  }

  /**
   * Computes copper winding resistance scaled to the given winding temperature.
   *
   * @param windingTemperatureCelsius current copper winding temperature in degrees Celsius
   * @return temperature-adjusted resistance in ohms
   */
  public double windingResistanceOhms(final double windingTemperatureCelsius) {
    final double scale = 1.0 + COPPER_TEMP_COEFF_PER_C * (windingTemperatureCelsius - 25.0);
    return nominalResistanceOhms() * StrictMath.max(0.2, scale);
  }

  /**
   * Computes motor torque constant {@code K_t} in N*m/A.
   *
   * @return torque constant in N*m/A
   */
  public double torqueConstantNmPerAmp() {
    return stallTorqueNm / stallCurrentAmps;
  }

  /**
   * Computes back-EMF speed constant {@code K_v} in (rad/s)/V.
   *
   * @return speed constant in rad/(s*V)
   */
  public double kvRadPerSecPerVolt() {
    final double freeSpeedRadPerSec = freeSpeedRpm * (2.0 * StrictMath.PI / 60.0);
    return freeSpeedRadPerSec / (nominalVoltageVolts - freeCurrentAmps * nominalResistanceOhms());
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
