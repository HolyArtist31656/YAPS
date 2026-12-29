// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import java.util.Objects;

/**
 * Stateful brushless motor + ESC model supporting Voltage and FOC Torque-Current control modes,
 * synchronous buck-converter stator/supply current limits, copper resistance heating, and 2-node
 * thermal derating.
 *
 * <p>Copper loss heats the winding. The free-running loss (bearing drag, windage and iron loss,
 * seen as free current) heats the housing. ESC losses are not part of the motor and heat neither
 * node.
 */
public final class BrushlessMotorThermalModel {

  private static final double ESC_EFFICIENCY = 0.95;
  private static final double QUIESCENT_CURRENT_AMPS = 0.05;
  private static final double DERATE_START_TEMP_C = 95.0;
  private static final double THERMAL_CUTOFF_TEMP_C = 115.0;

  private final BrushlessMotorPreset preset;
  private final double statorCurrentLimitAmps;
  private final double supplyCurrentLimitAmps;
  private final double ambientTemperatureCelsius;

  private double windingTemperatureCelsius;
  private double housingTemperatureCelsius;

  /**
   * Creates a stateful brushless motor electrical and thermal model.
   *
   * @param preset motor preset
   * @param statorCurrentLimitAmps maximum stator current magnitude in amps
   * @param supplyCurrentLimitAmps maximum DC bus supply current magnitude in amps
   * @param ambientTemperatureCelsius ambient air temperature in degrees Celsius
   */
  public BrushlessMotorThermalModel(
      final BrushlessMotorPreset preset,
      final double statorCurrentLimitAmps,
      final double supplyCurrentLimitAmps,
      final double ambientTemperatureCelsius) {
    this.preset = Objects.requireNonNull(preset, "preset");
    if (!Double.isFinite(statorCurrentLimitAmps) || statorCurrentLimitAmps <= 0.0) {
      throw new IllegalArgumentException("statorCurrentLimitAmps must be finite and positive");
    }
    if (!Double.isFinite(supplyCurrentLimitAmps) || supplyCurrentLimitAmps <= 0.0) {
      throw new IllegalArgumentException("supplyCurrentLimitAmps must be finite and positive");
    }
    if (!Double.isFinite(ambientTemperatureCelsius)) {
      throw new IllegalArgumentException("ambientTemperatureCelsius must be finite");
    }
    this.statorCurrentLimitAmps = statorCurrentLimitAmps;
    this.supplyCurrentLimitAmps = supplyCurrentLimitAmps;
    this.ambientTemperatureCelsius = ambientTemperatureCelsius;
    this.windingTemperatureCelsius = ambientTemperatureCelsius;
    this.housingTemperatureCelsius = ambientTemperatureCelsius;
  }

  /**
   * Steps the motor in Voltage control mode.
   *
   * @param commandedVoltageVolts requested motor voltage in volts
   * @param busVoltageVolts available ESC input bus voltage in volts
   * @param rotorVelocityRadPerSec rotor angular velocity in rad/s
   * @param dtSeconds fixed substep duration in seconds
   * @param output pre-allocated output container
   */
  public void stepVoltage(
      final double commandedVoltageVolts,
      final double busVoltageVolts,
      final double rotorVelocityRadPerSec,
      final double dtSeconds,
      final MotorElectricalState output) {
    validateStepInputs(commandedVoltageVolts, busVoltageVolts, rotorVelocityRadPerSec, dtSeconds);
    final double resistance = preset.windingResistanceOhms(windingTemperatureCelsius);
    final double backEmf = rotorVelocityRadPerSec / preset.kvRadPerSecPerVolt();
    final double clampedVoltage = clamp(commandedVoltageVolts, -busVoltageVolts, busVoltageVolts);
    final double rawStatorCurrent = (clampedVoltage - backEmf) / resistance;
    solveLimitsAndThermal(
        rawStatorCurrent,
        busVoltageVolts,
        rotorVelocityRadPerSec,
        resistance,
        backEmf,
        dtSeconds,
        output);
  }

  /**
   * Steps the motor in Field-Oriented Control (FOC) Torque-Current mode.
   *
   * @param commandedStatorCurrentAmps requested quadrature current {@code I_q} in amps
   * @param busVoltageVolts available ESC input bus voltage in volts
   * @param rotorVelocityRadPerSec rotor angular velocity in rad/s
   * @param dtSeconds fixed substep duration in seconds
   * @param output pre-allocated output container
   */
  public void stepTorqueCurrentFoc(
      final double commandedStatorCurrentAmps,
      final double busVoltageVolts,
      final double rotorVelocityRadPerSec,
      final double dtSeconds,
      final MotorElectricalState output) {
    validateStepInputs(
        commandedStatorCurrentAmps, busVoltageVolts, rotorVelocityRadPerSec, dtSeconds);
    final double resistance = preset.windingResistanceOhms(windingTemperatureCelsius);
    final double backEmf = rotorVelocityRadPerSec / preset.kvRadPerSecPerVolt();
    final double maxCurrentFromBus = (busVoltageVolts - backEmf) / resistance;
    final double minCurrentFromBus = (-busVoltageVolts - backEmf) / resistance;
    final double voltageFeasibleCurrent =
        clamp(commandedStatorCurrentAmps, minCurrentFromBus, maxCurrentFromBus);
    solveLimitsAndThermal(
        voltageFeasibleCurrent,
        busVoltageVolts,
        rotorVelocityRadPerSec,
        resistance,
        backEmf,
        dtSeconds,
        output);
  }

  /**
   * Evaluates the instantaneous DC-bus supply current in Voltage control mode without integrating
   * winding or housing temperatures.
   *
   * @param commandedVoltageVolts requested motor voltage in volts
   * @param busVoltageVolts candidate ESC input bus voltage in volts
   * @param rotorVelocityRadPerSec rotor angular velocity in rad/s
   * @return signed DC-bus supply current in amps (negative when regenerating)
   */
  public double previewSupplyCurrentVoltage(
      final double commandedVoltageVolts,
      final double busVoltageVolts,
      final double rotorVelocityRadPerSec) {
    validateStepInputs(commandedVoltageVolts, busVoltageVolts, rotorVelocityRadPerSec, 1.0);
    final double resistance = preset.windingResistanceOhms(windingTemperatureCelsius);
    final double backEmf = rotorVelocityRadPerSec / preset.kvRadPerSecPerVolt();
    final double clampedVoltage = clamp(commandedVoltageVolts, -busVoltageVolts, busVoltageVolts);
    final double rawStatorCurrent = (clampedVoltage - backEmf) / resistance;
    return previewLimitedSupplyCurrent(rawStatorCurrent, busVoltageVolts, resistance, backEmf);
  }

  /**
   * Evaluates the instantaneous DC-bus supply current in FOC Torque-Current mode without
   * integrating winding or housing temperatures.
   *
   * @param commandedStatorCurrentAmps requested quadrature current {@code I_q} in amps
   * @param busVoltageVolts candidate ESC input bus voltage in volts
   * @param rotorVelocityRadPerSec rotor angular velocity in rad/s
   * @return signed DC-bus supply current in amps (negative when regenerating)
   */
  public double previewSupplyCurrentTorqueCurrentFoc(
      final double commandedStatorCurrentAmps,
      final double busVoltageVolts,
      final double rotorVelocityRadPerSec) {
    validateStepInputs(commandedStatorCurrentAmps, busVoltageVolts, rotorVelocityRadPerSec, 1.0);
    final double resistance = preset.windingResistanceOhms(windingTemperatureCelsius);
    final double backEmf = rotorVelocityRadPerSec / preset.kvRadPerSecPerVolt();
    final double maxCurrentFromBus = (busVoltageVolts - backEmf) / resistance;
    final double minCurrentFromBus = (-busVoltageVolts - backEmf) / resistance;
    final double voltageFeasibleCurrent =
        clamp(commandedStatorCurrentAmps, minCurrentFromBus, maxCurrentFromBus);
    return previewLimitedSupplyCurrent(
        voltageFeasibleCurrent, busVoltageVolts, resistance, backEmf);
  }

  private double previewLimitedSupplyCurrent(
      final double unconstrainedStatorCurrent,
      final double busVoltageVolts,
      final double resistance,
      final double backEmf) {
    final double effectiveStatorLimit = statorCurrentLimitAmps * computeThermalScale();
    double statorCurrent =
        clamp(unconstrainedStatorCurrent, -effectiveStatorLimit, effectiveStatorLimit);
    double appliedVoltage =
        clamp(backEmf + statorCurrent * resistance, -busVoltageVolts, busVoltageVolts);
    double supplyCurrent = computeSupplyCurrent(appliedVoltage, statorCurrent, busVoltageVolts);
    if (supplyCurrent > supplyCurrentLimitAmps && busVoltageVolts > 1e-6) {
      final double maxBusPowerWatts =
          ESC_EFFICIENCY
              * busVoltageVolts
              * StrictMath.max(0.0, supplyCurrentLimitAmps - QUIESCENT_CURRENT_AMPS);
      final double disc = backEmf * backEmf + 4.0 * resistance * maxBusPowerWatts;
      final double sign = statorCurrent >= 0.0 ? 1.0 : -1.0;
      final double cappedMagnitude =
          StrictMath.max(
              0.0,
              (-sign * backEmf + StrictMath.sqrt(StrictMath.max(0.0, disc))) / (2.0 * resistance));
      statorCurrent = sign * StrictMath.min(StrictMath.abs(statorCurrent), cappedMagnitude);
      appliedVoltage =
          clamp(backEmf + statorCurrent * resistance, -busVoltageVolts, busVoltageVolts);
      supplyCurrent = computeSupplyCurrent(appliedVoltage, statorCurrent, busVoltageVolts);
    }
    return supplyCurrent;
  }

  private void solveLimitsAndThermal(
      final double unconstrainedStatorCurrent,
      final double busVoltageVolts,
      final double rotorVelocityRadPerSec,
      final double resistance,
      final double backEmf,
      final double dtSeconds,
      final MotorElectricalState output) {
    Objects.requireNonNull(output, "output");

    final double thermalScale = computeThermalScale();
    final boolean thermallyDerated = thermalScale < 1.0;
    final double effectiveStatorLimit = statorCurrentLimitAmps * thermalScale;
    double statorCurrent =
        clamp(unconstrainedStatorCurrent, -effectiveStatorLimit, effectiveStatorLimit);

    double appliedVoltage =
        clamp(backEmf + statorCurrent * resistance, -busVoltageVolts, busVoltageVolts);
    double supplyCurrent = computeSupplyCurrent(appliedVoltage, statorCurrent, busVoltageVolts);

    // Enforce synchronous buck-converter supply current limit when drawing positive bus power.
    if (supplyCurrent > supplyCurrentLimitAmps && busVoltageVolts > 1e-6) {
      final double maxBusPowerWatts =
          ESC_EFFICIENCY
              * busVoltageVolts
              * StrictMath.max(0.0, supplyCurrentLimitAmps - QUIESCENT_CURRENT_AMPS);
      final double disc = backEmf * backEmf + 4.0 * resistance * maxBusPowerWatts;
      final double sign = statorCurrent >= 0.0 ? 1.0 : -1.0;
      final double cappedMagnitude =
          StrictMath.max(
              0.0,
              (-sign * backEmf + StrictMath.sqrt(StrictMath.max(0.0, disc))) / (2.0 * resistance));
      statorCurrent = sign * StrictMath.min(StrictMath.abs(statorCurrent), cappedMagnitude);
      appliedVoltage =
          clamp(backEmf + statorCurrent * resistance, -busVoltageVolts, busVoltageVolts);
      supplyCurrent = computeSupplyCurrent(appliedVoltage, statorCurrent, busVoltageVolts);
    }

    final double frictionCurrent =
        StrictMath.abs(rotorVelocityRadPerSec) > 1e-6
            ? StrictMath.copySign(preset.freeCurrentAmps(), rotorVelocityRadPerSec)
            : 0.0;
    final double shaftTorque = preset.torqueConstantNmPerAmp() * (statorCurrent - frictionCurrent);

    // Drag power is removed from the shaft, so it must end up as heat. Taking it from back-EMF
    // makes copper loss plus drag equal the datasheet no-load input power for every motor.
    final double freeRunningLossWatts = backEmf * frictionCurrent;

    // 2-node thermal ODE integration (winding + housing).
    final double copperLossWatts = statorCurrent * statorCurrent * resistance;
    final double heatWindingToHousing =
        (windingTemperatureCelsius - housingTemperatureCelsius)
            / preset.windingToHousingOhmsThermal();
    final double heatHousingToAmbient =
        (housingTemperatureCelsius - ambientTemperatureCelsius)
            / preset.housingToAmbientOhmsThermal();

    windingTemperatureCelsius +=
        ((copperLossWatts - heatWindingToHousing) / preset.windingThermalCapJPerK()) * dtSeconds;
    housingTemperatureCelsius +=
        ((heatWindingToHousing + freeRunningLossWatts - heatHousingToAmbient)
                / preset.housingThermalCapJPerK())
            * dtSeconds;

    output.set(
        appliedVoltage,
        statorCurrent,
        supplyCurrent,
        shaftTorque,
        windingTemperatureCelsius,
        housingTemperatureCelsius,
        thermallyDerated);
  }

  private double computeThermalScale() {
    if (windingTemperatureCelsius <= DERATE_START_TEMP_C) {
      return 1.0;
    }
    if (windingTemperatureCelsius >= THERMAL_CUTOFF_TEMP_C) {
      return 0.0;
    }
    return (THERMAL_CUTOFF_TEMP_C - windingTemperatureCelsius)
        / (THERMAL_CUTOFF_TEMP_C - DERATE_START_TEMP_C);
  }

  /**
   * Converts the current in a motor to the current its controller takes from the battery.
   *
   * @param appliedVoltageVolts voltage at the motor in volts
   * @param statorCurrentAmps current in the motor in amps
   * @param busVoltageVolts battery voltage at the controller in volts
   * @return supply current in amps, negative while braking returns energy
   */
  public static double computeSupplyCurrent(
      final double appliedVoltageVolts,
      final double statorCurrentAmps,
      final double busVoltageVolts) {
    if (busVoltageVolts <= 1e-6) {
      return 0.0;
    }
    final double phasePower = appliedVoltageVolts * statorCurrentAmps;
    final double busPower =
        phasePower >= 0.0 ? phasePower / ESC_EFFICIENCY : phasePower * ESC_EFFICIENCY;
    return (busPower / busVoltageVolts) + QUIESCENT_CURRENT_AMPS;
  }

  private static double clamp(final double value, final double min, final double max) {
    return StrictMath.max(min, StrictMath.min(max, value));
  }

  private static void validateStepInputs(
      final double command,
      final double busVoltageVolts,
      final double rotorVelocityRadPerSec,
      final double dtSeconds) {
    if (!Double.isFinite(command)
        || !Double.isFinite(busVoltageVolts)
        || busVoltageVolts < 0.0
        || !Double.isFinite(rotorVelocityRadPerSec)
        || !Double.isFinite(dtSeconds)
        || dtSeconds <= 0.0) {
      throw new IllegalArgumentException("Motor electrical step inputs must be finite");
    }
  }
}
