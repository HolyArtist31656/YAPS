// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;

import java.util.function.DoubleConsumer;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Voltage;
import yaps.core.bus.CanBusProfile;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.electrical.LeadAcidBatteryPreset;
import yaps.core.electrical.MotorThermalPreset;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.scene.RobotModel;
import yaps.core.sensors.BodyFrameImuPreset;
import yaps.spi.HardwareSimulationAdapter;
import yaps.spi.MechanismActuator;

/**
 * A {@link RobotSimConfig} that starts with the swerve drive of the YAMS docs.
 *
 * <ul>
 *   <li>One NEO per module for driving
 *   <li>4 in wheels and a drive reduction of 6.75
 *   <li>Modules 0.3 m forward or back and 0.3 m to the side of the center, so a track width of 0.6
 *       m
 *   <li>A stator current limit of 40 A
 * </ul>
 *
 * <p>YAMS has no default for the mass, the tread, the battery or the supply current limit. These
 * stay as in {@link RobotSimConfig}. Set what differs on your robot:
 *
 * <pre>{@code
 * SwerveRobotSimConfig robot = new SwerveRobotSimConfig().withMass(Kilograms.of(52));
 * SimWorld world = new SimWorld(new SimWorldConfig(robot));
 * }</pre>
 *
 * <p>The values are copies. YAPS does not read your YAMS config, so change both if you change one.
 */
public final class SwerveRobotSimConfig extends RobotSimConfig {

  private static final Distance MODULE_OFFSET = Meters.of(0.3);
  private static final Distance WHEEL_DIAMETER = Inches.of(4.0);
  private static final double DRIVE_GEARING = 6.75;
  private static final Current DRIVE_STATOR_LIMIT = Amps.of(40.0);

  /** Creates a config for the swerve drive of the YAMS docs, with the mass of the base class. */
  public SwerveRobotSimConfig() {
    super.withTrackWidth(MODULE_OFFSET.times(2.0));
    super.withWheelRadius(WHEEL_DIAMETER.div(2.0));
    super.withDriveMotor(neo());
    super.withGearing(DRIVE_GEARING);
    super.withStatorCurrentLimit(DRIVE_STATOR_LIMIT);
  }

  /** Avoids the factory in {@code DCMotor}, whose name differs between WPILib 2027 releases. */
  private static DCMotor neo() {
    BrushlessMotorPreset neo = BrushlessMotorPreset.NEO;
    return new DCMotor(
        neo.nominalVoltageVolts(),
        neo.stallTorqueNm(),
        neo.stallCurrentAmps(),
        neo.freeCurrentAmps(),
        neo.freeSpeedRadPerSec(),
        1);
  }

  @Override
  public SwerveRobotSimConfig withMass(final Mass robotMass) {
    super.withMass(robotMass);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withTrackWidth(final Distance width) {
    super.withTrackWidth(width);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withWheel(final SwerveWheelPreset preset) {
    super.withWheel(preset);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withWheelRadius(final Distance radius) {
    super.withWheelRadius(radius);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withCenterOfMassHeight(final Distance height) {
    super.withCenterOfMassHeight(height);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withDriveMotor(final DCMotor motor) {
    super.withDriveMotor(motor);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withMotorThermal(final MotorThermalPreset thermal) {
    super.withMotorThermal(thermal);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withGearing(final double motorTurnsPerWheelTurn) {
    super.withGearing(motorTurnsPerWheelTurn);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withStatorCurrentLimit(final Current limit) {
    super.withStatorCurrentLimit(limit);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withSupplyCurrentLimit(final Current limit) {
    super.withSupplyCurrentLimit(limit);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withBrownoutVoltage(final Voltage voltage) {
    super.withBrownoutVoltage(voltage);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withBattery(final LeadAcidBatteryPreset preset) {
    super.withBattery(preset);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withImu(final BodyFrameImuPreset preset) {
    super.withImu(preset);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withCanBus(final CanBusProfile profile) {
    super.withCanBus(profile);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withDriveAdapters(
      final HardwareSimulationAdapter frontLeft,
      final HardwareSimulationAdapter frontRight,
      final HardwareSimulationAdapter backLeft,
      final HardwareSimulationAdapter backRight) {
    super.withDriveAdapters(frontLeft, frontRight, backLeft, backRight);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withMechanisms(final MechanismActuator... motors) {
    super.withMechanisms(motors);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withStepListener(final DoubleConsumer listener) {
    super.withStepListener(listener);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withRobotModel(final RobotModel model) {
    super.withRobotModel(model);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withGamePieceVariation(final GamePieceVariationSpec variation) {
    super.withGamePieceVariation(variation);
    return this;
  }

  @Override
  public SwerveRobotSimConfig withSeed(final long randomSeed) {
    super.withSeed(randomSeed);
    return this;
  }
}
