// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import java.util.Objects;

/**
 * Brushless DC motor electromechanical constants at 12 V and lumped 2-node thermal constants for
 * competition FRC actuators.
 *
 * <p><b>Electrical constants</b> (free speed, free current, stall torque, stall current) equal the
 * factory values in WPILib 2027 {@code org.wpilib.math.system.DCMotor}, read at allwpilib commit
 * {@code f1e1d73}. WPILib takes the Kraken and Minion values from CTRE's published dynamometer
 * tests.
 *
 * <p><b>Thermal constants</b> are engineering estimates. WPILib has no thermal data, and no vendor
 * source is recorded for the capacitances and resistances here. Treat winding temperatures as
 * indicative, not as a prediction for a specific motor.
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

  /** Kraken X60 in trapezoidal commutation. Source: {@code DCMotor.getKrakenX60}. */
  public static final BrushlessMotorPreset KRAKEN_X60_TRAPEZOIDAL =
      new BrushlessMotorPreset(
          "kraken_x60_trapezoidal", 12.0, 6065.0, 2.0, 7.157, 374.4, 48.0, 240.0, 1.0, 3.2);

  /** Kraken X60 in Field-Oriented Control (FOC). Source: {@code DCMotor.getKrakenX60Foc}. */
  public static final BrushlessMotorPreset KRAKEN_X60_FOC =
      new BrushlessMotorPreset(
          "kraken_x60_foc", 12.0, 5785.0, 2.0, 9.362, 476.1, 48.0, 240.0, 1.0, 3.2);

  /** Kraken X44 in trapezoidal commutation. Source: {@code DCMotor.getKrakenX44}. */
  public static final BrushlessMotorPreset KRAKEN_X44_TRAPEZOIDAL =
      new BrushlessMotorPreset(
          "kraken_x44_trapezoidal", 12.0, 7758.0, 2.0, 4.113, 279.1, 36.0, 180.0, 1.2, 3.8);

  /** Kraken X44 in FOC. Source: {@code DCMotor.getKrakenX44Foc}. */
  public static final BrushlessMotorPreset KRAKEN_X44_FOC =
      new BrushlessMotorPreset(
          "kraken_x44_foc", 12.0, 7368.0, 2.0, 5.011, 329.2, 36.0, 180.0, 1.2, 3.8);

  /**
   * CTRE Minion. Source: {@code DCMotor.getMinion}. The thermal constants are copied from the
   * Kraken X44 as a placeholder of similar size, not measured on a Minion.
   */
  public static final BrushlessMotorPreset MINION =
      new BrushlessMotorPreset("minion", 12.0, 7704.0, 2.0, 3.173, 211.6, 36.0, 180.0, 1.2, 3.8);

  /** REV Robotics NEO Vortex. Source: {@code DCMotor.getNeoVortex}. */
  public static final BrushlessMotorPreset NEO_VORTEX =
      new BrushlessMotorPreset("neo_vortex", 12.0, 6784.0, 3.6, 3.60, 211.0, 42.0, 210.0, 1.1, 3.5);

  /** REV Robotics NEO 1.1. Source: {@code DCMotor.getNeo}. */
  public static final BrushlessMotorPreset NEO =
      new BrushlessMotorPreset("neo", 12.0, 5676.0, 1.8, 2.60, 105.0, 38.0, 190.0, 1.2, 3.8);

  /**
   * REV Robotics NEO 2.0. Source: {@code DCMotor.getNeo2}, which cites REV's NEO 2.0 page. The
   * published 2027.0.0-alpha-8 artifact does not have that factory yet. The thermal constants are
   * copied from {@link #NEO}, not measured on a NEO 2.0.
   */
  public static final BrushlessMotorPreset NEO_2 =
      new BrushlessMotorPreset("neo_2", 12.0, 5676.0, 1.8, 3.75, 150.0, 38.0, 190.0, 1.2, 3.8);

  /** Falcon 500 in trapezoidal commutation. Source: {@code DCMotor.getFalcon500}. */
  public static final BrushlessMotorPreset FALCON_500_TRAPEZOIDAL =
      new BrushlessMotorPreset(
          "falcon_500_trapezoidal", 12.0, 6380.0, 1.5, 4.69, 257.0, 45.0, 220.0, 1.1, 3.4);

  /** Falcon 500 in FOC. Source: {@code DCMotor.getFalcon500Foc}. */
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
   * Computes the unloaded rotor speed at nominal voltage.
   *
   * @return free speed in rad/s
   */
  public double freeSpeedRadPerSec() {
    return freeSpeedRpm * (2.0 * StrictMath.PI / 60.0);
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
    return freeSpeedRadPerSec() / (nominalVoltageVolts - freeCurrentAmps * nominalResistanceOhms());
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
