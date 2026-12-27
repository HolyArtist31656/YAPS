// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Meters;

import java.util.Objects;
import org.jspecify.annotations.Nullable;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Distance;
import yaps.core.runtime.SimRobot;
import yaps.spi.HardwareSimulationAdapter;

/**
 * One motor (or several on one gearbox) that moves a joint of a custom YAPS robot.
 *
 * <p>The MJCF needs a {@code <motor>} actuator with the default gear of 1 on the joint. Positive
 * voltage moves the joint in its positive direction.
 *
 * <p>Connect your motor controller in one of two ways:
 *
 * <ul>
 *   <li>{@link #withAdapter}: YAPS reads and updates it every 1 ms.
 *   <li>{@link #setVoltage} and {@link #getState}: your own code moves the values, from any thread.
 * </ul>
 */
public final class MechanismMotor {
  /**
   * Motor state after a physics step. The rotor is before the gearbox.
   *
   * @param rotorPositionRad rotor position in radians, not wrapped
   * @param rotorVelocityRadPerSec rotor velocity in rad/s
   * @param appliedVolts voltage the motor got, after the battery limit
   * @param statorCurrentAmps current of all the motors together, with the sign of the torque
   * @param busVolts battery voltage
   */
  public record State(
      double rotorPositionRad,
      double rotorVelocityRadPerSec,
      double appliedVolts,
      double statorCurrentAmps,
      double busVolts) {}

  private final String actuator;
  private final String joint;
  private final DCMotor motor;
  private final double rotorRadPerJointUnit;
  private @Nullable HardwareSimulationAdapter adapter;

  private volatile double requestedVolts;
  private volatile State state = new State(0.0, 0.0, 0.0, 0.0, 12.0);

  private MechanismMotor(
      final String actuator,
      final String joint,
      final DCMotor motor,
      final double rotorRadPerJointUnit) {
    this.actuator = Objects.requireNonNull(actuator);
    this.joint = Objects.requireNonNull(joint);
    this.motor = Objects.requireNonNull(motor);
    if (!Double.isFinite(rotorRadPerJointUnit) || rotorRadPerJointUnit <= 0.0) {
      throw new IllegalArgumentException("The gear ratio and radius must be more than 0");
    }
    this.rotorRadPerJointUnit = rotorRadPerJointUnit;
  }

  /**
   * A motor on a hinge joint, such as an arm, turret, roller or flywheel.
   *
   * @param actuator name of the {@code <motor>} in the MJCF
   * @param joint name of the hinge joint in the MJCF
   * @param motor motor model, for example {@code DCMotor.getKrakenX60Foc(2)} for two motors
   * @param reduction motor turns per turn of the joint
   * @return the motor
   */
  public static MechanismMotor hinge(
      final String actuator, final String joint, final DCMotor motor, final double reduction) {
    return new MechanismMotor(actuator, joint, motor, reduction);
  }

  /**
   * A motor on a slide joint, such as an elevator.
   *
   * @param actuator name of the {@code <motor>} in the MJCF
   * @param joint name of the slide joint in the MJCF
   * @param motor motor model, for example {@code DCMotor.getKrakenX60Foc(2)} for two motors
   * @param reduction motor turns per turn of the drum
   * @param drumRadius how far this joint slides per radian of the drum. On a cascade elevator where
   *     the joint is one of several stages, that is less than the real radius.
   * @return the motor
   */
  public static MechanismMotor slide(
      final String actuator,
      final String joint,
      final DCMotor motor,
      final double reduction,
      final Distance drumRadius) {
    return new MechanismMotor(actuator, joint, motor, reduction / drumRadius.in(Meters));
  }

  /**
   * Connects a simulated motor controller, usually a {@link MotorSimAdapter}.
   *
   * @param adapter used only on the thread that steps the world
   * @return this motor
   */
  public MechanismMotor withAdapter(final HardwareSimulationAdapter adapter) {
    this.adapter = Objects.requireNonNull(adapter);
    return this;
  }

  /**
   * Sets the voltage until the next call. Has no effect with an adapter.
   *
   * @param volts voltage; a value that is not finite counts as 0
   */
  public void setVoltage(final double volts) {
    requestedVolts = Double.isFinite(volts) ? volts : 0.0;
  }

  /**
   * Returns the latest state. Safe to call from any thread.
   *
   * @return the state after the latest physics step
   */
  public State getState() {
    return state;
  }

  /** Runs on the world's thread, once per 1 ms physics step. */
  void step(final SimRobot robot, final double busVolts, final double timeSeconds) {
    double position = robot.getJointPosition(joint) * rotorRadPerJointUnit;
    double velocity = robot.getJointVelocity(joint) * rotorRadPerJointUnit;

    HardwareSimulationAdapter controller = adapter;
    double volts = requestedVolts;
    if (controller != null) {
      double command = controller.readCommandedOutput(timeSeconds);
      volts = Double.isFinite(command) ? command : 0.0;
    }
    volts = Math.clamp(volts, -busVolts, busVolts);

    double current = motor.getCurrent(velocity, volts);
    robot.setMotorCommand(actuator, motor.getTorque(current) * rotorRadPerJointUnit);

    state = new State(position, velocity, volts, current, busVolts);
    if (controller != null) {
      controller.publishPhysicsState(position, velocity, busVolts, current, timeSeconds);
    }
  }
}
