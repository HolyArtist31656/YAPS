// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Millimeters;

import java.util.List;
import java.util.function.DoubleConsumer;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Voltage;
import yaps.core.bus.CanBusProfile;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.drivetrain.TankDriveLayout;
import yaps.core.electrical.LeadAcidBatteryPreset;
import yaps.core.electrical.MotorThermalPreset;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.scene.RobotModel;
import yaps.core.sensors.BodyFrameImuPreset;
import yaps.spi.HardwareSimulationAdapter;
import yaps.spi.MechanismActuator;

/**
 * A {@link RobotSimConfig} for a tank drive with six wheels, of which the middle two are lower.
 *
 * <p>It starts with AndyMark's AM14U6 in the square size, the drive base of the FIRST Kitbot:
 *
 * <ul>
 *   <li>Two CIM motors per side, with the included gears of 8.45
 *   <li>Six HiGrip wheels of 6 in, 550 mm from left to right and 222.5 mm from axle to axle
 *   <li>Middle wheels that are 1.78 mm lower
 *   <li>A stator current limit of 60 A per motor
 * </ul>
 *
 * <p>The mass is that of {@link RobotSimConfig}, so set your own:
 *
 * <pre>{@code
 * TankRobotSimConfig robot =
 *     new TankRobotSimConfig().withMass(Kilograms.of(42)).withDriveAdapters(left, right);
 * SimWorld world = new SimWorld(new SimWorldConfig(robot));
 * }</pre>
 *
 * <p>How easily the robot turns depends on {@link #withTreadStiffness}. Its default is a guess.
 *
 * <p>YAPS has no heating data for a CIM and uses that of a NEO, so the motor temperature is a guess
 * too. All other robots of the world drive like swerve robots. The field must not have ramps yet.
 */
public final class TankRobotSimConfig extends RobotSimConfig {

  private static final Distance TRACK_WIDTH = Millimeters.of(550.0);
  private static final double GEARING = 8.45;
  private static final Current STATOR_LIMIT = Amps.of(60.0);

  /** A guess: no wheel was measured. Rough trials used 60 N at a drop of 1.78 mm. */
  private static final double DEFAULT_TREAD_STIFFNESS = 34.0;

  private Distance axleSpacing = Millimeters.of(222.5);
  private Distance centerDrop = Millimeters.of(1.78);
  private int motorsPerSide = 2;
  private double treadStiffness = DEFAULT_TREAD_STIFFNESS;
  private List<HardwareSimulationAdapter> sideMotors = List.of();

  /** Creates a config for the AM14U6 in the square size, with the mass of the base class. */
  public TankRobotSimConfig() {
    super.withTrackWidth(TRACK_WIDTH);
    super.withWheel(SwerveWheelPreset.ANDYMARK_HIGRIP);
    // WPILib has the numbers of the CIM: 2.42 N*m and 133 A at stall, 5310 rpm without load.
    super.withDriveMotor(DCMotor.getCIM(1));
    super.withGearing(GEARING);
    super.withStatorCurrentLimit(STATOR_LIMIT);
  }

  /**
   * Sets the distance from the middle axle to the front one, which is also that to the rear one.
   *
   * @param spacing distance between two axles, above zero
   * @return this config
   */
  public TankRobotSimConfig withAxleSpacing(final Distance spacing) {
    requirePositive("withAxleSpacing(Distance)", spacing.in(Meters), "m");
    this.axleSpacing = spacing;
    return this;
  }

  /**
   * Sets how much lower the middle wheels are. A larger drop makes turning easier.
   *
   * @param drop height difference, or zero for six level wheels
   * @return this config
   */
  public TankRobotSimConfig withCenterDrop(final Distance drop) {
    double meters = drop.in(Meters);
    if (!Double.isFinite(meters) || meters < 0.0) {
      throw new RobotSimConfigurationException(
          "TankRobotSimConfig.withCenterDrop(Distance)",
          "needs a finite value of zero or more, but got " + meters + " m");
    }
    this.centerDrop = drop;
    return this;
  }

  /**
   * Sets how many motors drive each side. They share the load equally.
   *
   * @param count motors on one gearbox, at least 1
   * @return this config
   */
  public TankRobotSimConfig withMotorsPerSide(final int count) {
    if (count < 1) {
      throw new RobotSimConfigurationException(
          "TankRobotSimConfig.withMotorsPerSide(int)", "needs at least 1, but got " + count);
    }
    this.motorsPerSide = count;
    return this;
  }

  /**
   * Sets how hard it is to squash the tread of one wheel together with the carpet under it.
   *
   * <p>Soft wheels put more weight on the front and rear wheels, which makes turning harder. The
   * default of 34 N/mm is a guess. To match a real robot, time a few turns in place at a fixed
   * voltage and change this value until the simulation needs the same time.
   *
   * @param newtonsPerMillimeter force per millimeter, above zero
   * @return this config
   */
  public TankRobotSimConfig withTreadStiffness(final double newtonsPerMillimeter) {
    requirePositive("withTreadStiffness(double)", newtonsPerMillimeter, "N/mm");
    this.treadStiffness = newtonsPerMillimeter;
    return this;
  }

  /**
   * Connects the simulated drive motors of your robot code, one for each side.
   *
   * <p>If a side has several motors, pass the leader. The world reads the voltages 1000 times per
   * second and sends the rotor state 250 times per second. The current it sends is that of one
   * motor. Positive voltage drives forward on both sides.
   *
   * @param left motor of the left side
   * @param right motor of the right side
   * @return this config
   */
  public TankRobotSimConfig withDriveAdapters(
      final HardwareSimulationAdapter left, final HardwareSimulationAdapter right) {
    if (left == null || right == null) {
      throw new RobotSimConfigurationException(
          "TankRobotSimConfig.withDriveAdapters(left, right)", "needs a value, but got null");
    }
    this.sideMotors = List.of(left, right);
    return this;
  }

  /**
   * Always fails, because a tank drive has no four modules.
   *
   * @throws RobotSimConfigurationException always
   */
  @Override
  public TankRobotSimConfig withDriveAdapters(
      final HardwareSimulationAdapter frontLeft,
      final HardwareSimulationAdapter frontRight,
      final HardwareSimulationAdapter backLeft,
      final HardwareSimulationAdapter backRight) {
    throw new RobotSimConfigurationException(
        "TankRobotSimConfig.withDriveAdapters(frontLeft, frontRight, backLeft, backRight)",
        "is for swerve modules. Use withDriveAdapters(left, right) with the leader of each side");
  }

  /**
   * Returns the distance between two axles.
   *
   * @return axle spacing
   */
  public Distance getAxleSpacing() {
    return axleSpacing;
  }

  /**
   * Returns how much lower the middle wheels are.
   *
   * @return height difference
   */
  public Distance getCenterDrop() {
    return centerDrop;
  }

  /**
   * Returns how many motors drive each side.
   *
   * @return motors per side
   */
  public int getMotorsPerSide() {
    return motorsPerSide;
  }

  /**
   * Returns how hard it is to squash the tread and the carpet.
   *
   * @return force per millimeter for one wheel, in N/mm
   */
  public double getTreadStiffness() {
    return treadStiffness;
  }

  /**
   * Returns the connected drive motors.
   *
   * @return left and right, or an empty list if there are none
   */
  @Override
  public List<HardwareSimulationAdapter> getDriveAdapters() {
    return sideMotors;
  }

  /**
   * Copies the wheel positions and motor count into the format of the physics engine.
   *
   * @return immutable copy
   */
  public TankDriveLayout toDriveLayout() {
    return new TankDriveLayout(
        axleSpacing.in(Meters), centerDrop.in(Meters), motorsPerSide, treadStiffness * 1000.0);
  }

  private static void requirePositive(
      final String method, final double value, final String unitName) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new RobotSimConfigurationException(
          "TankRobotSimConfig." + method,
          "needs a finite value above zero, but got " + value + " " + unitName);
    }
  }

  @Override
  public TankRobotSimConfig withMass(final Mass robotMass) {
    super.withMass(robotMass);
    return this;
  }

  @Override
  public TankRobotSimConfig withTrackWidth(final Distance width) {
    super.withTrackWidth(width);
    return this;
  }

  @Override
  public TankRobotSimConfig withWheel(final SwerveWheelPreset preset) {
    super.withWheel(preset);
    return this;
  }

  @Override
  public TankRobotSimConfig withWheelRadius(final Distance radius) {
    super.withWheelRadius(radius);
    return this;
  }

  @Override
  public TankRobotSimConfig withCenterOfMassHeight(final Distance height) {
    super.withCenterOfMassHeight(height);
    return this;
  }

  @Override
  public TankRobotSimConfig withDriveMotor(final DCMotor motor) {
    super.withDriveMotor(motor);
    return this;
  }

  @Override
  public TankRobotSimConfig withMotorThermal(final MotorThermalPreset thermal) {
    super.withMotorThermal(thermal);
    return this;
  }

  @Override
  public TankRobotSimConfig withGearing(final double motorTurnsPerWheelTurn) {
    super.withGearing(motorTurnsPerWheelTurn);
    return this;
  }

  @Override
  public TankRobotSimConfig withStatorCurrentLimit(final Current limit) {
    super.withStatorCurrentLimit(limit);
    return this;
  }

  @Override
  public TankRobotSimConfig withSupplyCurrentLimit(final Current limit) {
    super.withSupplyCurrentLimit(limit);
    return this;
  }

  @Override
  public TankRobotSimConfig withBrownoutVoltage(final Voltage voltage) {
    super.withBrownoutVoltage(voltage);
    return this;
  }

  @Override
  public TankRobotSimConfig withBattery(final LeadAcidBatteryPreset preset) {
    super.withBattery(preset);
    return this;
  }

  @Override
  public TankRobotSimConfig withImu(final BodyFrameImuPreset preset) {
    super.withImu(preset);
    return this;
  }

  @Override
  public TankRobotSimConfig withCanBus(final CanBusProfile profile) {
    super.withCanBus(profile);
    return this;
  }

  @Override
  public TankRobotSimConfig withMechanisms(final MechanismActuator... motors) {
    super.withMechanisms(motors);
    return this;
  }

  @Override
  public TankRobotSimConfig withStepListener(final DoubleConsumer listener) {
    super.withStepListener(listener);
    return this;
  }

  @Override
  public TankRobotSimConfig withRobotModel(final RobotModel model) {
    super.withRobotModel(model);
    return this;
  }

  @Override
  public TankRobotSimConfig withGamePieceVariation(final GamePieceVariationSpec variation) {
    super.withGamePieceVariation(variation);
    return this;
  }

  @Override
  public TankRobotSimConfig withSeed(final long randomSeed) {
    super.withSeed(randomSeed);
    return this;
  }
}
