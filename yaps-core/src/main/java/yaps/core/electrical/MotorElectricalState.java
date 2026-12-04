// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

/**
 * Reusable zero-allocation output container for brushless motor electromechanical and thermal
 * simulation steps.
 */
public final class MotorElectricalState {

  private double appliedVoltageVolts;
  private double statorCurrentAmps;
  private double supplyCurrentAmps;
  private double shaftTorqueNm;
  private double windingTemperatureCelsius;
  private double housingTemperatureCelsius;
  private boolean thermallyDerated;

  /** Creates a zeroed electrical state container. */
  public MotorElectricalState() {}

  /**
   * Overwrites all electrical and thermal outputs in place.
   *
   * @param appliedVoltageVolts effective phase voltage in volts
   * @param statorCurrentAmps quadrature stator current in amps
   * @param supplyCurrentAmps DC bus supply current in amps (negative during regeneration)
   * @param shaftTorqueNm net motor shaft torque in N*m
   * @param windingTemperatureCelsius copper winding temperature in degrees Celsius
   * @param housingTemperatureCelsius motor housing temperature in degrees Celsius
   * @param thermallyDerated {@code true} if ESC thermal foldback is active
   */
  public void set(
      final double appliedVoltageVolts,
      final double statorCurrentAmps,
      final double supplyCurrentAmps,
      final double shaftTorqueNm,
      final double windingTemperatureCelsius,
      final double housingTemperatureCelsius,
      final boolean thermallyDerated) {
    this.appliedVoltageVolts = appliedVoltageVolts;
    this.statorCurrentAmps = statorCurrentAmps;
    this.supplyCurrentAmps = supplyCurrentAmps;
    this.shaftTorqueNm = shaftTorqueNm;
    this.windingTemperatureCelsius = windingTemperatureCelsius;
    this.housingTemperatureCelsius = housingTemperatureCelsius;
    this.thermallyDerated = thermallyDerated;
  }

  /**
   * Returns effective applied motor voltage in volts.
   *
   * @return applied voltage in volts
   */
  public double appliedVoltageVolts() {
    return appliedVoltageVolts;
  }

  /**
   * Returns motor stator current in amps.
   *
   * @return stator current in amps
   */
  public double statorCurrentAmps() {
    return statorCurrentAmps;
  }

  /**
   * Returns DC bus supply current in amps.
   *
   * @return supply current in amps
   */
  public double supplyCurrentAmps() {
    return supplyCurrentAmps;
  }

  /**
   * Returns net motor shaft torque in N*m.
   *
   * @return shaft torque in N*m
   */
  public double shaftTorqueNm() {
    return shaftTorqueNm;
  }

  /**
   * Returns copper winding temperature in degrees Celsius.
   *
   * @return winding temperature in C
   */
  public double windingTemperatureCelsius() {
    return windingTemperatureCelsius;
  }

  /**
   * Returns motor housing temperature in degrees Celsius.
   *
   * @return housing temperature in C
   */
  public double housingTemperatureCelsius() {
    return housingTemperatureCelsius;
  }

  /**
   * Returns whether thermal current derating is active.
   *
   * @return {@code true} if thermally derated
   */
  public boolean isThermallyDerated() {
    return thermallyDerated;
  }
}
