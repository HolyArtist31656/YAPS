// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.spi;

/**
 * Vendor-neutral hardware simulation adapter contract decoupling {@code yaps-core} from CTRE
 * Phoenix 6 ({@code TalonFXSimState}), REVLib ({@code SparkSim}), YAMS, and AdvantageKit IO layers.
 */
public interface HardwareSimulationAdapter {

  /**
   * Returns a permanent descriptive adapter identifier (for example, {@code "phoenix-talonfx"} or
   * {@code "rev-spark"}).
   *
   * @return non-empty adapter name
   */
  String adapterName();

  /**
   * Reads the latest voltage or torque-current command issued by user robot code or onboard ESC
   * firmware.
   *
   * @param simulatedTimeSeconds current deterministic simulation timestamp in seconds
   * @return commanded actuator output in SI units (volts or amps depending on mode)
   */
  double readCommandedOutput(double simulatedTimeSeconds);

  /**
   * Feeds updated physical rotor kinematics and local bus voltage back into the vendor firmware
   * simulator or AdvantageKit IO inputs.
   *
   * @param rotorPositionRadians continuous pre-gearbox rotor position in radians
   * @param rotorVelocityRadPerSec pre-gearbox rotor angular velocity in rad/s
   * @param busVoltageVolts local ESC supply voltage after battery sag and wire drop
   * @param simulatedTimeSeconds current deterministic simulation timestamp in seconds
   */
  void publishPhysicsState(
      double rotorPositionRadians,
      double rotorVelocityRadPerSec,
      double busVoltageVolts,
      double simulatedTimeSeconds);

  /**
   * Feeds updated rotor kinematics, bus voltage and stator current back into the vendor simulator.
   *
   * <p>{@code YapsWorld} calls this method. By default it drops the current and calls {@link
   * #publishPhysicsState(double, double, double, double)}, so override it only to read the current.
   *
   * @param rotorPositionRadians continuous pre-gearbox rotor position in radians
   * @param rotorVelocityRadPerSec pre-gearbox rotor angular velocity in rad/s
   * @param busVoltageVolts local ESC supply voltage after battery sag and wire drop
   * @param statorCurrentAmps signed motor stator current in amps
   * @param simulatedTimeSeconds current deterministic simulation timestamp in seconds
   */
  default void publishPhysicsState(
      final double rotorPositionRadians,
      final double rotorVelocityRadPerSec,
      final double busVoltageVolts,
      final double statorCurrentAmps,
      final double simulatedTimeSeconds) {
    publishPhysicsState(
        rotorPositionRadians, rotorVelocityRadPerSec, busVoltageVolts, simulatedTimeSeconds);
  }
}
