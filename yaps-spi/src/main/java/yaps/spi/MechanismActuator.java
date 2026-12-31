// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.spi;

/**
 * One motor, or several on one gearbox, that moves a joint of a custom robot.
 *
 * <p>The world calls the methods once per 1 ms step on its own thread, in this order: {@link
 * #readCommand}, {@link #supplyCurrentAmps} many times while it looks for the battery voltage,
 * {@link #step} and, after the physics step, {@link #publishState}.
 *
 * <p>Joint values are in meters for a slide joint and in radians for a hinge.
 */
public interface MechanismActuator {

  /**
   * Returns the actuator that applies the force. It has to be a {@code <motor>} with a gear of 1.
   *
   * @return actuator name in the MJCF
   */
  String actuatorName();

  /**
   * Returns the joint that the actuator moves.
   *
   * @return slide or hinge joint name in the MJCF
   */
  String jointName();

  /**
   * Reads the command of the motor controller, which then holds for this step.
   *
   * @param jointVelocity joint velocity in m/s or rad/s
   * @param timeSeconds simulated time in seconds
   */
  void readCommand(double jointVelocity, double timeSeconds);

  /**
   * Returns the battery current at a possible battery voltage. Must not change what {@link #step}
   * or a later call returns.
   *
   * @param busVolts battery voltage in volts, zero or more
   * @param outputScale part of the output that is left close to a brownout, from 0 to 1
   * @return current in amps, negative while braking returns energy
   */
  double supplyCurrentAmps(double busVolts, double outputScale);

  /**
   * Applies the command at the battery voltage of this step.
   *
   * @param busVolts battery voltage in volts, zero or more
   * @param outputScale part of the output that is left close to a brownout, from 0 to 1
   * @return force in N or torque in N*m on the joint
   */
  double step(double busVolts, double outputScale);

  /**
   * Sends the motion of the joint back to the motor controller. The world also calls it once with
   * the starting position, at time 0.
   *
   * @param jointPosition joint position in meters or radians
   * @param jointVelocity joint velocity in m/s or rad/s
   * @param busVolts battery voltage in volts
   * @param timeSeconds simulated time in seconds
   */
  void publishState(
      double jointPosition, double jointVelocity, double busVolts, double timeSeconds);
}
