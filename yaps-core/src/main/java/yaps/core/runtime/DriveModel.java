// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

/**
 * Drive of one robot: turns motor voltages into the force and torque that push its chassis.
 *
 * <p>{@link YapsWorld} first previews the motor current to solve the battery voltage, and then
 * steps the drive with that voltage.
 */
interface DriveModel {

  /** Returns how many motor voltages the drive takes: one per swerve module or tank side. */
  int inputCount();

  /** Drives with the voltages of {@link #setVoltage}. */
  void useOpenLoopVoltage();

  void setVoltage(int input, double voltage);

  /** Scales how much force the tires can carry. Contacts inside MuJoCo do not change. */
  void setGripScale(double scale);

  /** Forgets the load transfer after a teleport to rest. */
  void clearMotion();

  /**
   * Prepares {@link #previewPreparedSupplyCurrentAmps} for the next step without changing the
   * drive.
   *
   * @param state robot pose and velocity
   * @param onCarpet true to skip the wheel height check, for a world without MuJoCo
   * @return whether this drive has motors that draw current
   */
  boolean prepareElectricalPreview(ChassisState state, boolean onCarpet);

  /**
   * Returns the summed motor supply current at a battery voltage.
   *
   * @param busVolts battery voltage at the motor controllers
   * @param outputScale brownout throttle in [0, 1]
   */
  double previewPreparedSupplyCurrentAmps(double busVolts, double outputScale);

  /**
   * Computes the wheel forces for the next physics step.
   *
   * @param state robot pose and velocity
   * @param busVolts battery voltage at the motor controllers
   * @param outputScale brownout throttle in [0, 1], applied to motor output only
   * @param onCarpet true to skip the wheel height check, for a world without MuJoCo
   * @param dtSeconds motor model step
   */
  void step(
      ChassisState state, double busVolts, double outputScale, boolean onCarpet, double dtSeconds);

  double forceX();

  double forceY();

  double torqueX();

  double torqueY();

  double torqueZ();

  /** Returns the summed motor supply current, negative while braking returns energy. */
  double supplyCurrentAmps();

  double peakWindingCelsius();

  double rotorPosition(int input);

  double rotorVelocity(int input);

  /** Returns the stator current of one motor of this input. */
  double statorCurrentAmps(int input);
}
