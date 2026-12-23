// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import yaps.spi.HardwareSimulationAdapter;
import yaps.wpilib.MotorSimAdapter;

/**
 * Functional bridge implementing {@link HardwareSimulationAdapter} for WPILib motor controllers,
 * CTRE Phoenix 6 {@code TalonFXSimState}, REVLib {@code SparkSim}, and AdvantageKit IO layers.
 *
 * @deprecated Use {@link MotorSimAdapter}. This class forwards to it.
 */
@Deprecated
public final class WpilibMotorControllerAdapter implements HardwareSimulationAdapter {

  /**
   * Callback receiving physical rotor kinematics and bus voltage: at 250 Hz when the adapter is
   * registered with {@code withHardwareAdapter(...)}, or once per {@link
   * WpilibSwerveSimBridge#update()} when it is not.
   */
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

  /** Same callback as {@link RotorStateConsumer}, with the stator current in addition. */
  @FunctionalInterface
  public interface RotorStateWithCurrentConsumer {

    /**
     * Applies updated physical rotor state to a vendor simulator or AdvantageKit IO layer.
     *
     * @param rotorPositionRadians continuous pre-gearbox rotor position in radians
     * @param rotorVelocityRadPerSec pre-gearbox rotor angular velocity in rad/s
     * @param busVoltageVolts local ESC supply voltage in volts
     * @param statorCurrentAmps signed motor stator current in amps
     * @param simulatedTimeSeconds deterministic simulation timestamp in seconds
     */
    void accept(
        double rotorPositionRadians,
        double rotorVelocityRadPerSec,
        double busVoltageVolts,
        double statorCurrentAmps,
        double simulatedTimeSeconds);
  }

  private final MotorSimAdapter motor;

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
    this(adapterName, voltageCommandSupplier, withoutCurrent(stateConsumer));
  }

  /**
   * Creates an adapter whose callback also receives the stator current.
   *
   * @param adapterName descriptive non-blank adapter identifier
   * @param voltageCommandSupplier supplier returning commanded motor voltage in volts
   * @param stateConsumer consumer receiving rotor kinematics, bus voltage and stator current
   */
  public WpilibMotorControllerAdapter(
      final String adapterName,
      final DoubleSupplier voltageCommandSupplier,
      final RotorStateWithCurrentConsumer stateConsumer) {
    Objects.requireNonNull(stateConsumer, "stateConsumer must not be null");
    this.motor = new MotorSimAdapter(adapterName, voltageCommandSupplier, stateConsumer::accept);
  }

  private static RotorStateWithCurrentConsumer withoutCurrent(final RotorStateConsumer consumer) {
    Objects.requireNonNull(consumer, "stateConsumer must not be null");
    return (position, velocity, busVoltage, statorCurrent, time) ->
        consumer.accept(position, velocity, busVoltage, time);
  }

  @Override
  public String adapterName() {
    return motor.adapterName();
  }

  @Override
  public double readCommandedOutput(final double simulatedTimeSeconds) {
    return motor.readCommandedOutput(simulatedTimeSeconds);
  }

  @Override
  public void publishPhysicsState(
      final double rotorPositionRadians,
      final double rotorVelocityRadPerSec,
      final double busVoltageVolts,
      final double simulatedTimeSeconds) {
    motor.publishPhysicsState(
        rotorPositionRadians, rotorVelocityRadPerSec, busVoltageVolts, simulatedTimeSeconds);
  }

  @Override
  public void publishPhysicsState(
      final double rotorPositionRadians,
      final double rotorVelocityRadPerSec,
      final double busVoltageVolts,
      final double statorCurrentAmps,
      final double simulatedTimeSeconds) {
    motor.publishPhysicsState(
        rotorPositionRadians,
        rotorVelocityRadPerSec,
        busVoltageVolts,
        statorCurrentAmps,
        simulatedTimeSeconds);
  }
}
