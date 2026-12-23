// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import yaps.spi.HardwareSimulationAdapter;

/**
 * Connects one simulated motor controller, such as a {@code TalonFXSimState} or a {@code SparkSim},
 * to the drive motor of a swerve module.
 *
 * <p>YAPS reads the voltage your robot code asks for, and sends back how the rotor moved:
 *
 * <pre>{@code
 * MotorSimAdapter frontLeft =
 *     MotorSimAdapter.withUnits(
 *         "front left",
 *         () -> talonSim.getMotorVoltageMeasure(),
 *         (position, velocity, battery, current, time) -> {
 *           talonSim.setSupplyVoltage(battery);
 *           talonSim.setRawRotorPosition(position);
 *           talonSim.setRotorVelocity(velocity);
 *         });
 * }</pre>
 *
 * <p>Pass four of them to {@code RobotSimConfig.withDriveAdapters(...)} or to {@link
 * SwerveDriveSim}.
 */
public final class MotorSimAdapter implements HardwareSimulationAdapter {

  /** Receives the state of a rotor as plain numbers. */
  @FunctionalInterface
  public interface RotorFeedback {

    /**
     * Updates the simulated motor controller.
     *
     * @param rotorPositionRadians rotor position before the gearbox in radians, not wrapped
     * @param rotorVelocityRadPerSec rotor velocity before the gearbox in rad/s
     * @param busVoltageVolts battery voltage in volts
     * @param statorCurrentAmps stator current in amps, with the sign of the motor torque
     * @param simulatedTimeSeconds simulated time in seconds
     */
    void accept(
        double rotorPositionRadians,
        double rotorVelocityRadPerSec,
        double busVoltageVolts,
        double statorCurrentAmps,
        double simulatedTimeSeconds);
  }

  /** Receives the state of a rotor with units. */
  @FunctionalInterface
  public interface RotorFeedbackWithUnits {

    /**
     * Updates the simulated motor controller.
     *
     * @param rotorPosition rotor position before the gearbox, not wrapped
     * @param rotorVelocity rotor velocity before the gearbox
     * @param busVoltage battery voltage
     * @param statorCurrent stator current, with the sign of the motor torque
     * @param simulatedTime simulated time
     */
    void accept(
        Angle rotorPosition,
        AngularVelocity rotorVelocity,
        Voltage busVoltage,
        Current statorCurrent,
        Time simulatedTime);
  }

  private final String name;
  private final DoubleSupplier commandedVolts;
  private final RotorFeedback feedback;

  /**
   * Creates an adapter that works with plain numbers.
   *
   * @param name name of the motor, for error messages
   * @param commandedVolts supplies the voltage your robot code asks for, in volts; a value that is
   *     not finite counts as zero
   * @param feedback receives the state of the rotor
   */
  public MotorSimAdapter(
      final String name, final DoubleSupplier commandedVolts, final RotorFeedback feedback) {
    if (Objects.requireNonNull(name, "name must not be null").isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    this.name = name;
    this.commandedVolts = Objects.requireNonNull(commandedVolts, "commandedVolts must not be null");
    this.feedback = Objects.requireNonNull(feedback, "feedback must not be null");
  }

  /**
   * Creates an adapter that works with WPILib units.
   *
   * @param name name of the motor, for error messages
   * @param commandedVoltage supplies the voltage your robot code asks for
   * @param feedback receives the state of the rotor
   * @return new adapter
   */
  public static MotorSimAdapter withUnits(
      final String name,
      final Supplier<Voltage> commandedVoltage,
      final RotorFeedbackWithUnits feedback) {
    Objects.requireNonNull(commandedVoltage, "commandedVoltage must not be null");
    Objects.requireNonNull(feedback, "feedback must not be null");
    return new MotorSimAdapter(
        name,
        () -> commandedVoltage.get().in(Volts),
        (position, velocity, busVolts, statorAmps, time) ->
            feedback.accept(
                Radians.of(position),
                RadiansPerSecond.of(velocity),
                Volts.of(busVolts),
                Amps.of(statorAmps),
                Seconds.of(time)));
  }

  @Override
  public String adapterName() {
    return name;
  }

  @Override
  public double readCommandedOutput(final double simulatedTimeSeconds) {
    double volts = commandedVolts.getAsDouble();
    return Double.isFinite(volts) ? volts : 0.0;
  }

  @Override
  public void publishPhysicsState(
      final double rotorPositionRadians,
      final double rotorVelocityRadPerSec,
      final double busVoltageVolts,
      final double simulatedTimeSeconds) {
    publishPhysicsState(
        rotorPositionRadians, rotorVelocityRadPerSec, busVoltageVolts, 0.0, simulatedTimeSeconds);
  }

  @Override
  public void publishPhysicsState(
      final double rotorPositionRadians,
      final double rotorVelocityRadPerSec,
      final double busVoltageVolts,
      final double statorCurrentAmps,
      final double simulatedTimeSeconds) {
    feedback.accept(
        rotorPositionRadians,
        rotorVelocityRadPerSec,
        busVoltageVolts,
        statorCurrentAmps,
        simulatedTimeSeconds);
  }
}
