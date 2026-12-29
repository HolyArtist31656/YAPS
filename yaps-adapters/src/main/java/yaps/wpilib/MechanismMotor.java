// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;

import java.util.Objects;
import java.util.function.IntFunction;
import org.jspecify.annotations.Nullable;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import yaps.core.electrical.BrushlessMotorThermalModel;
import yaps.spi.HardwareSimulationAdapter;
import yaps.spi.MechanismActuator;

/**
 * One motor (or several on one gearbox) that moves a joint of a custom YAPS robot.
 *
 * <p>Pass it to {@code RobotSimConfig.withMechanisms(...)}. The MJCF needs a {@code <motor>}
 * actuator with the default gear of 1 on the joint. Positive voltage moves the joint in its
 * positive direction.
 *
 * <p>Connect your motor controller in one of two ways:
 *
 * <ul>
 *   <li>{@link #withAdapter}: YAPS reads and updates it every 1 ms.
 *   <li>{@link #setVoltage} and {@link #getState}: your own code moves the values, from any thread.
 * </ul>
 */
public final class MechanismMotor implements MechanismActuator {
  /** Stator current limit of a TalonFX that is not configured, in amps. */
  public static final double DEFAULT_STATOR_CURRENT_LIMIT_AMPS = 120.0;

  /**
   * Motor state after a physics step. The rotor is before the gearbox.
   *
   * @param rotorPositionRad rotor position in radians, not wrapped
   * @param rotorVelocityRadPerSec rotor velocity in rad/s
   * @param appliedVolts voltage the motor got, after the battery and current limits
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
  private final int motorCount;
  private final double rotorRadPerJointUnit;
  private double statorCurrentLimitAmps;
  private @Nullable HardwareSimulationAdapter adapter;

  private volatile double requestedVolts;

  // Only used on the thread that steps the world.
  private double commandVolts;
  private double commandVelocity;
  private double appliedVolts;
  private double statorAmps;

  // Latest state for other threads. Kept as numbers, so that a step does not allocate.
  private final Object stateLock = new Object();
  private double statePosition;
  private double stateVelocity;
  private double stateAppliedVolts;
  private double stateStatorAmps;
  private double stateBusVolts = 12.0;

  private MechanismMotor(
      final String actuator,
      final String joint,
      final IntFunction<DCMotor> motor,
      final int motorCount,
      final double rotorRadPerJointUnit) {
    this.actuator = Objects.requireNonNull(actuator);
    this.joint = Objects.requireNonNull(joint);
    if (motorCount < 1) {
      throw new IllegalArgumentException("The number of motors must be at least 1");
    }
    if (!Double.isFinite(rotorRadPerJointUnit) || rotorRadPerJointUnit <= 0.0) {
      throw new IllegalArgumentException("The gear ratio and radius must be more than 0");
    }
    this.motor = Objects.requireNonNull(motor.apply(motorCount));
    this.motorCount = motorCount;
    this.rotorRadPerJointUnit = rotorRadPerJointUnit;
    this.statorCurrentLimitAmps = DEFAULT_STATOR_CURRENT_LIMIT_AMPS * motorCount;
  }

  /**
   * A motor on a hinge joint, such as an arm, turret, roller or flywheel.
   *
   * @param actuator name of the {@code <motor>} in the MJCF
   * @param joint name of the hinge joint in the MJCF
   * @param motor motor model, for example {@code DCMotor::getKrakenX60Foc}
   * @param motorCount how many of these motors share the gearbox
   * @param reduction motor turns per turn of the joint
   * @return the motor
   */
  public static MechanismMotor hinge(
      final String actuator,
      final String joint,
      final IntFunction<DCMotor> motor,
      final int motorCount,
      final double reduction) {
    return new MechanismMotor(actuator, joint, motor, motorCount, reduction);
  }

  /**
   * A motor on a slide joint, such as an elevator.
   *
   * @param actuator name of the {@code <motor>} in the MJCF
   * @param joint name of the slide joint in the MJCF
   * @param motor motor model, for example {@code DCMotor::getKrakenX60Foc}
   * @param motorCount how many of these motors share the gearbox
   * @param reduction motor turns per turn of the drum
   * @param drumRadius how far this joint slides per radian of the drum. On a cascade elevator where
   *     the joint is one of several stages, that is less than the real radius.
   * @return the motor
   */
  public static MechanismMotor slide(
      final String actuator,
      final String joint,
      final IntFunction<DCMotor> motor,
      final int motorCount,
      final double reduction,
      final Distance drumRadius) {
    return new MechanismMotor(
        actuator, joint, motor, motorCount, reduction / drumRadius.in(Meters));
  }

  /**
   * Connects a simulated motor controller, usually a {@link MotorSimAdapter}.
   *
   * @param controller used only on the thread that steps the world
   * @return this motor
   */
  public MechanismMotor withAdapter(final HardwareSimulationAdapter controller) {
    this.adapter = Objects.requireNonNull(controller);
    return this;
  }

  /**
   * Limits the current inside each motor, while it drives and while it brakes. Use the limit from
   * the config of your motor controller. The default is that of a TalonFX, 120 A.
   *
   * @param limit limit per motor, more than zero
   * @return this motor
   */
  public MechanismMotor withStatorCurrentLimit(final Current limit) {
    double amps = limit.in(Amps);
    if (!Double.isFinite(amps) || amps <= 0.0) {
      throw new IllegalArgumentException("The stator current limit must be more than 0 A");
    }
    this.statorCurrentLimitAmps = amps * motorCount;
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
    synchronized (stateLock) {
      return new State(
          statePosition, stateVelocity, stateAppliedVolts, stateStatorAmps, stateBusVolts);
    }
  }

  @Override
  public String actuatorName() {
    return actuator;
  }

  @Override
  public String jointName() {
    return joint;
  }

  @Override
  public void readCommand(final double jointVelocity, final double timeSeconds) {
    commandVelocity = jointVelocity * rotorRadPerJointUnit;
    HardwareSimulationAdapter controller = adapter;
    if (controller == null) {
      commandVolts = requestedVolts;
    } else {
      double command = controller.readCommandedOutput(timeSeconds);
      commandVolts = Double.isFinite(command) ? command : 0.0;
    }
  }

  @Override
  public double supplyCurrentAmps(final double busVolts, final double outputScale) {
    double volts = limitedVolts(busVolts, outputScale);
    return BrushlessMotorThermalModel.computeSupplyCurrent(
        volts, motor.getCurrent(commandVelocity, volts), busVolts);
  }

  @Override
  public double step(final double busVolts, final double outputScale) {
    appliedVolts = limitedVolts(busVolts, outputScale);
    statorAmps = motor.getCurrent(commandVelocity, appliedVolts);
    return motor.getTorque(statorAmps) * rotorRadPerJointUnit;
  }

  @Override
  public void publishState(
      final double jointPosition,
      final double jointVelocity,
      final double busVolts,
      final double timeSeconds) {
    double position = jointPosition * rotorRadPerJointUnit;
    double velocity = jointVelocity * rotorRadPerJointUnit;
    synchronized (stateLock) {
      statePosition = position;
      stateVelocity = velocity;
      stateAppliedVolts = appliedVolts;
      stateStatorAmps = statorAmps;
      stateBusVolts = busVolts;
    }
    HardwareSimulationAdapter controller = adapter;
    if (controller != null) {
      controller.publishPhysicsState(position, velocity, busVolts, statorAmps, timeSeconds);
    }
  }

  /** Returns the voltage that the battery and the current limit leave of the command. */
  private double limitedVolts(final double busVolts, final double outputScale) {
    double volts = Math.clamp(commandVolts * outputScale, -busVolts, busVolts);
    double amps = motor.getCurrent(commandVelocity, volts);
    if (Math.abs(amps) > statorCurrentLimitAmps) {
      double limited = Math.copySign(statorCurrentLimitAmps, amps);
      volts = Math.clamp(commandVelocity / motor.Kv + limited * motor.R, -busVolts, busVolts);
    }
    return volts;
  }
}
