// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import yaps.spi.HardwareSimulationAdapter;

/**
 * Functional bridge implementing {@link HardwareSimulationAdapter} for WPILib motor controllers,
 * CTRE Phoenix 6 {@code TalonFXSimState}, REVLib {@code SparkSim}, and AdvantageKit IO layers.
 */
public final class WpilibMotorControllerAdapter implements HardwareSimulationAdapter {

  /** Callback receiving physical rotor kinematics and bus voltage at 250 Hz. */
  @FunctionalInterface
  public interface RotorStateConsumer {

    /**
     * Applies updated physical rotor state to a vendor simulator or AdvantageKit IO layer.
     *
     * @param rotorPositionRadians continuous pre-gearbox rotor position in radians
     * @param rotorVelocityRadPerSec pre-gearbox rotor angular velocity in rad/s
     * @param busVoltageVolts local ESC supply voltage in volts
     * @param simulatedTimeSeconds deterministic simulation timestamp in seconds
     */
    void accept(
        double rotorPositionRadians,
        double rotorVelocityRadPerSec,
        double busVoltageVolts,
        double simulatedTimeSeconds);
  }

  private final String adapterName;
  private final DoubleSupplier voltageCommandSupplier;
  private final RotorStateConsumer stateConsumer;

  /**
   * Creates a WPILib/vendor motor controller adapter backed by primitive functional hooks.
   *
   * @param adapterName descriptive non-blank adapter identifier
   * @param voltageCommandSupplier supplier returning commanded motor voltage in volts
   * @param stateConsumer consumer receiving updated rotor kinematics and bus voltage
   */
  public WpilibMotorControllerAdapter(
      final String adapterName,
      final DoubleSupplier voltageCommandSupplier,
      final RotorStateConsumer stateConsumer) {
    Objects.requireNonNull(adapterName, "adapterName must not be null");
    if (adapterName.isBlank()) {
      throw new IllegalArgumentException("adapterName must not be blank");
    }
    this.adapterName = adapterName;
    this.voltageCommandSupplier =
        Objects.requireNonNull(voltageCommandSupplier, "voltageCommandSupplier must not be null");
    this.stateConsumer = Objects.requireNonNull(stateConsumer, "stateConsumer must not be null");
  }

  @Override
  public String adapterName() {
    return adapterName;
  }

  @Override
  public double readCommandedOutput(final double simulatedTimeSeconds) {
    double commanded = voltageCommandSupplier.getAsDouble();
    return Double.isFinite(commanded) ? commanded : 0.0;
  }

  @Override
  public void publishPhysicsState(
      final double rotorPositionRadians,
      final double rotorVelocityRadPerSec,
      final double busVoltageVolts,
      final double simulatedTimeSeconds) {
    stateConsumer.accept(
        rotorPositionRadians, rotorVelocityRadPerSec, busVoltageVolts, simulatedTimeSeconds);
  }
}
