// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import java.util.Optional;
import java.util.function.DoubleConsumer;
import java.util.stream.Stream;
import org.jspecify.annotations.Nullable;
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
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.scene.RobotModel;
import yaps.core.sensors.BodyFrameImuPreset;
import yaps.spi.HardwareSimulationAdapter;
import yaps.spi.MechanismActuator;

/**
 * Describes your robot to the simulation: its weight, size, wheels, motors and battery.
 *
 * <p>Every value has a default for a typical swerve robot, so set only what differs on yours:
 *
 * <pre>{@code
 * RobotSimConfig robot =
 *     new RobotSimConfig()
 *         .withMass(Kilograms.of(55))
 *         .withTrackWidth(Meters.of(0.58))
 *         .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE)
 *         .withDriveMotor(DCMotor.getKrakenX60Foc(1))
 *         .withGearing(6.75)
 *         .withStatorCurrentLimit(Amps.of(60))
 *         .withSupplyCurrentLimit(Amps.of(40));
 *
 * SimWorld world = new SimWorld(new SimWorldConfig(robot));
 * }</pre>
 *
 * <p>There is no {@code build()}. A world copies the values when it is created, so later changes to
 * this object only affect worlds you create afterwards.
 *
 * <p>A value that cannot be simulated throws a {@link RobotSimConfigurationException} that names
 * the method to fix.
 *
 * <p>{@link SwerveRobotSimConfig} starts with the swerve drive of the YAMS docs instead.
 */
@SuppressWarnings("deprecation") // RobotSimulationConfig is still the engine's own format.
public class RobotSimConfig {

  private Mass mass = Kilograms.of(56.0);
  private Distance trackWidth = Meters.of(0.60);
  private SwerveWheelPreset wheel = SwerveWheelPreset.BILLET_BLUE_NITRILE;
  private Distance wheelRadius = Meters.of(wheel.radiusMeters());
  private Distance centerOfMassHeight =
      Meters.of(RobotSimulationConfig.DEFAULT_CENTER_OF_MASS_HEIGHT_METERS);
  private DCMotor driveMotor = DCMotor.getKrakenX60Foc(1);
  private @Nullable MotorThermalPreset motorThermal;
  private double gearing = RobotSimulationConfig.DEFAULT_DRIVE_GEAR_RATIO;
  private Current statorCurrentLimit =
      Amps.of(RobotSimulationConfig.DEFAULT_DRIVE_STATOR_CURRENT_LIMIT_AMPS);
  private Current supplyCurrentLimit =
      Amps.of(RobotSimulationConfig.DEFAULT_DRIVE_SUPPLY_CURRENT_LIMIT_AMPS);
  private Voltage brownoutVoltage = Volts.of(RobotSimulationConfig.DEFAULT_BROWNOUT_VOLTAGE_VOLTS);
  private LeadAcidBatteryPreset battery = LeadAcidBatteryPreset.COMPETITION;
  private List<MechanismActuator> mechanisms = List.of();
  private @Nullable DoubleConsumer stepListener;
  private BodyFrameImuPreset imu = BodyFrameImuPreset.PIGEON_TWO;
  private CanBusProfile canBus = CanBusProfile.CAN_CLASSIC;
  private List<HardwareSimulationAdapter> driveAdapters = List.of();
  private @Nullable RobotModel robotModel;
  private GamePieceVariationSpec gamePieceVariation = GamePieceVariationSpec.none();
  private long seed = 2026L;

  /** Creates a config for a typical swerve robot: 56 kg, 4 in wheels and Kraken X60 motors. */
  public RobotSimConfig() {}

  /**
   * Sets the mass of the robot with bumpers and battery.
   *
   * @param robotMass total mass, above zero
   * @return this config
   */
  public RobotSimConfig withMass(final Mass robotMass) {
    String method = "RobotSimConfig.withMass(Mass)";
    requirePositive(method, requireValue(method, robotMass).in(Kilograms), "kg");
    this.mass = robotMass;
    return this;
  }

  /**
   * Sets the distance between the left and right wheels. The wheelbase is the same.
   *
   * @param width distance between wheel centers, above zero
   * @return this config
   */
  public RobotSimConfig withTrackWidth(final Distance width) {
    String method = "RobotSimConfig.withTrackWidth(Distance)";
    requirePositive(method, requireValue(method, width).in(Meters), "m");
    this.trackWidth = width;
    return this;
  }

  /**
   * Selects the wheel, which sets both its grip and its radius.
   *
   * <p>This replaces an earlier {@link #withWheelRadius}. Call that one afterwards if your wheel
   * has another size.
   *
   * @param preset wheel and tread
   * @return this config
   */
  public RobotSimConfig withWheel(final SwerveWheelPreset preset) {
    this.wheel = requireValue("RobotSimConfig.withWheel(SwerveWheelPreset)", preset);
    this.wheelRadius = Meters.of(preset.radiusMeters());
    return this;
  }

  /**
   * Sets the wheel radius, for example for worn tread. The grip stays that of {@link #withWheel}.
   *
   * @param radius distance from the axle to the carpet, above zero
   * @return this config
   */
  public RobotSimConfig withWheelRadius(final Distance radius) {
    String method = "RobotSimConfig.withWheelRadius(Distance)";
    requirePositive(method, requireValue(method, radius).in(Meters), "m");
    this.wheelRadius = radius;
    return this;
  }

  /**
   * Sets how high the center of mass sits above the carpet. A tall robot with grippy wheels tips.
   *
   * @param height height above the carpet, above zero
   * @return this config
   */
  public RobotSimConfig withCenterOfMassHeight(final Distance height) {
    String method = "RobotSimConfig.withCenterOfMassHeight(Distance)";
    requirePositive(method, requireValue(method, height).in(Meters), "m");
    this.centerOfMassHeight = height;
    return this;
  }

  /**
   * Selects the drive motor of one swerve module. All four modules use the same one.
   *
   * <p>Pass {@code 1} as the number of motors, as in {@code DCMotor.getKrakenX60Foc(1)}. YAPS picks
   * the thermal data of the closest known motor unless you call {@link #withMotorThermal}.
   *
   * @param motor drive motor of one module
   * @return this config
   */
  public RobotSimConfig withDriveMotor(final DCMotor motor) {
    String method = "RobotSimConfig.withDriveMotor(DCMotor)";
    requireValue(method, motor);
    requirePositive(method, motor.nominalVoltage, "V nominal voltage");
    requirePositive(method, motor.stallTorque, "N*m stall torque");
    requirePositive(method, motor.stallCurrent, "A stall current");
    requirePositive(method, motor.freeCurrent, "A free current");
    requirePositive(method, motor.freeSpeed, "rad/s free speed");
    this.driveMotor = motor;
    return this;
  }

  /**
   * Sets how fast the drive motors heat up, instead of the choice made from the motor.
   *
   * @param thermal thermal data of one drive motor
   * @return this config
   */
  public RobotSimConfig withMotorThermal(final MotorThermalPreset thermal) {
    this.motorThermal =
        requireValue("RobotSimConfig.withMotorThermal(MotorThermalPreset)", thermal);
    return this;
  }

  /**
   * Sets the drive reduction.
   *
   * @param motorTurnsPerWheelTurn motor turns for one wheel turn, such as {@code 6.75}
   * @return this config
   */
  public RobotSimConfig withGearing(final double motorTurnsPerWheelTurn) {
    requirePositive(
        "RobotSimConfig.withGearing(double)", motorTurnsPerWheelTurn, "motor turns per wheel turn");
    this.gearing = motorTurnsPerWheelTurn;
    return this;
  }

  /**
   * Sets the stator current limit of each drive motor, for driving and braking.
   *
   * @param limit limit per motor, above zero
   * @return this config
   */
  public RobotSimConfig withStatorCurrentLimit(final Current limit) {
    String method = "RobotSimConfig.withStatorCurrentLimit(Current)";
    requirePositive(method, requireValue(method, limit).in(Amps), "A");
    this.statorCurrentLimit = limit;
    return this;
  }

  /**
   * Sets the supply current limit of each drive motor, for driving and braking.
   *
   * @param limit limit per motor, above zero
   * @return this config
   */
  public RobotSimConfig withSupplyCurrentLimit(final Current limit) {
    String method = "RobotSimConfig.withSupplyCurrentLimit(Current)";
    requirePositive(method, requireValue(method, limit).in(Amps), "A");
    this.supplyCurrentLimit = limit;
    return this;
  }

  /**
   * Sets the battery voltage at which the drive motors are cut off. They weaken over the last volt
   * above it.
   *
   * @param voltage brownout voltage, zero or more
   * @return this config
   */
  public RobotSimConfig withBrownoutVoltage(final Voltage voltage) {
    String method = "RobotSimConfig.withBrownoutVoltage(Voltage)";
    double volts = requireValue(method, voltage).in(Volts);
    if (!Double.isFinite(volts) || volts < 0.0) {
      throw new RobotSimConfigurationException(
          method, "needs a voltage of 0 V or more, but got " + volts + " V");
    }
    this.brownoutVoltage = voltage;
    return this;
  }

  /**
   * Selects the battery.
   *
   * @param preset battery pack
   * @return this config
   */
  public RobotSimConfig withBattery(final LeadAcidBatteryPreset preset) {
    this.battery = requireValue("RobotSimConfig.withBattery(LeadAcidBatteryPreset)", preset);
    return this;
  }

  /**
   * Selects the IMU, which sets its noise and drift.
   *
   * @param preset IMU
   * @return this config
   */
  public RobotSimConfig withImu(final BodyFrameImuPreset preset) {
    this.imu = requireValue("RobotSimConfig.withImu(BodyFrameImuPreset)", preset);
    return this;
  }

  /**
   * Selects the timing of the CAN bus model that {@code SimWorld.getCanBus()} returns.
   *
   * <p>The simulation does not delay your motors or sensors with it. Send your own frames through
   * the model if you want to see their latency.
   *
   * @param profile {@link CanBusProfile#CAN_CLASSIC}, the default, or {@link
   *     CanBusProfile#CAN_FD_SYSTEMCORE}
   * @return this config
   */
  public RobotSimConfig withCanBus(final CanBusProfile profile) {
    this.canBus = requireValue("RobotSimConfig.withCanBus(CanBusProfile)", profile);
    return this;
  }

  /**
   * Connects the simulated drive motors of your robot code.
   *
   * <p>The world reads their voltages 1000 times per second and sends them their rotor state 250
   * times per second. Give them their steering angles with {@code SimRobot.setModuleAngles(...)}.
   *
   * @param frontLeft front-left drive motor
   * @param frontRight front-right drive motor
   * @param backLeft back-left drive motor
   * @param backRight back-right drive motor
   * @return this config
   */
  public RobotSimConfig withDriveAdapters(
      final HardwareSimulationAdapter frontLeft,
      final HardwareSimulationAdapter frontRight,
      final HardwareSimulationAdapter backLeft,
      final HardwareSimulationAdapter backRight) {
    String method = "RobotSimConfig.withDriveAdapters(...)";
    this.driveAdapters =
        List.of(
            requireValue(method, frontLeft),
            requireValue(method, frontRight),
            requireValue(method, backLeft),
            requireValue(method, backRight));
    return this;
  }

  /**
   * Connects the motors that move the joints of {@link #withRobotModel}.
   *
   * <p>The world steps them 1000 times per second, and they draw current from the same battery as
   * the drive motors. They replace {@code SimRobot.setMotorCommand(...)} for their actuators.
   *
   * @param motors every mechanism motor of the robot, usually {@code MechanismMotor} objects
   * @return this config
   */
  public RobotSimConfig withMechanisms(final MechanismActuator... motors) {
    String method = "RobotSimConfig.withMechanisms(...)";
    this.mechanisms = Stream.of(motors).map(motor -> requireValue(method, motor)).toList();
    return this;
  }

  /**
   * Runs your code after every 1 ms step, on the thread that steps the world.
   *
   * @param listener gets the simulated time in seconds
   * @return this config
   */
  public RobotSimConfig withStepListener(final DoubleConsumer listener) {
    this.stepListener = requireValue("RobotSimConfig.withStepListener(DoubleConsumer)", listener);
    return this;
  }

  /**
   * Replaces the built-in box chassis with a robot from its own MJCF file.
   *
   * <p>Mass and center of mass then come from the MJCF, and {@link #withMass} and {@link
   * #withCenterOfMassHeight} have no effect. It works on every field, but it has to be the only
   * robot, and it needs the native library. A start pose inside a part of the field is an error.
   *
   * @param model robot model
   * @return this config
   */
  public RobotSimConfig withRobotModel(final RobotModel model) {
    this.robotModel = requireValue("RobotSimConfig.withRobotModel(RobotModel)", model);
    return this;
  }

  /**
   * Makes game pieces differ slightly in mass and stiffness, as real ones do.
   *
   * @param variation spread between game pieces
   * @return this config
   */
  public RobotSimConfig withGamePieceVariation(final GamePieceVariationSpec variation) {
    this.gamePieceVariation =
        requireValue("RobotSimConfig.withGamePieceVariation(GamePieceVariationSpec)", variation);
    return this;
  }

  /**
   * Sets the seed of all random numbers. The same seed and the same inputs give the same run.
   *
   * @param randomSeed any number
   * @return this config
   */
  public RobotSimConfig withSeed(final long randomSeed) {
    this.seed = randomSeed;
    return this;
  }

  /**
   * Returns the mass of the robot.
   *
   * @return total mass
   */
  public Mass getMass() {
    return mass;
  }

  /**
   * Returns the distance between the left and right wheels.
   *
   * @return track width
   */
  public Distance getTrackWidth() {
    return trackWidth;
  }

  /**
   * Returns the selected wheel.
   *
   * @return wheel preset
   */
  public SwerveWheelPreset getWheel() {
    return wheel;
  }

  /**
   * Returns the wheel radius the simulation uses.
   *
   * @return radius from {@link #withWheel} or {@link #withWheelRadius}, whichever came last
   */
  public Distance getWheelRadius() {
    return wheelRadius;
  }

  /**
   * Returns how high the center of mass sits above the carpet.
   *
   * @return center of mass height
   */
  public Distance getCenterOfMassHeight() {
    return centerOfMassHeight;
  }

  /**
   * Returns the drive motor of one module.
   *
   * @return drive motor
   */
  public DCMotor getDriveMotor() {
    return driveMotor;
  }

  /**
   * Returns the thermal data of the drive motors.
   *
   * @return data from {@link #withMotorThermal}, or that of the known motor closest to the drive
   *     motor
   */
  public MotorThermalPreset getMotorThermal() {
    MotorThermalPreset chosen = motorThermal;
    return chosen != null ? chosen : MotorThermalPreset.closestTo(driveMotor);
  }

  /**
   * Returns the drive reduction.
   *
   * @return motor turns per wheel turn
   */
  public double getGearing() {
    return gearing;
  }

  /**
   * Returns the stator current limit of each drive motor.
   *
   * @return stator current limit
   */
  public Current getStatorCurrentLimit() {
    return statorCurrentLimit;
  }

  /**
   * Returns the supply current limit of each drive motor.
   *
   * @return supply current limit
   */
  public Current getSupplyCurrentLimit() {
    return supplyCurrentLimit;
  }

  /**
   * Returns the battery voltage at which the drive motors are cut off.
   *
   * @return brownout voltage
   */
  public Voltage getBrownoutVoltage() {
    return brownoutVoltage;
  }

  /**
   * Returns the selected battery.
   *
   * @return battery preset
   */
  public LeadAcidBatteryPreset getBattery() {
    return battery;
  }

  /**
   * Returns the selected IMU.
   *
   * @return IMU preset
   */
  public BodyFrameImuPreset getImu() {
    return imu;
  }

  /**
   * Returns the timing of the CAN bus model.
   *
   * @return CAN bus profile
   */
  public CanBusProfile getCanBus() {
    return canBus;
  }

  /**
   * Returns the connected drive motors.
   *
   * @return front left, front right, back left and back right, or an empty list if there are none
   */
  public List<HardwareSimulationAdapter> getDriveAdapters() {
    return driveAdapters;
  }

  /**
   * Returns the connected mechanism motors.
   *
   * @return immutable list, empty if there are none
   */
  public List<MechanismActuator> getMechanisms() {
    return mechanisms;
  }

  /**
   * Returns the code that runs after every 1 ms step.
   *
   * @return listener, or empty if there is none
   */
  public Optional<DoubleConsumer> getStepListener() {
    return Optional.ofNullable(stepListener);
  }

  /**
   * Returns the custom robot.
   *
   * @return robot model, or empty for the built-in chassis
   */
  public Optional<RobotModel> getRobotModel() {
    return Optional.ofNullable(robotModel);
  }

  /**
   * Returns the spread between game pieces.
   *
   * @return game piece variation
   */
  public GamePieceVariationSpec getGamePieceVariation() {
    return gamePieceVariation;
  }

  /**
   * Returns the seed of all random numbers.
   *
   * @return seed
   */
  public long getSeed() {
    return seed;
  }

  /**
   * Copies the current values into the immutable format of the physics engine.
   *
   * <p>{@code SimWorld} calls this for you. It holds everything except {@link #getRobotModel()},
   * {@link #getMechanisms()}, {@link #getStepListener()} and {@link #getCanBus()}.
   *
   * @return immutable copy
   */
  public RobotSimulationConfig toImmutableConfig() {
    RobotSimulationConfig.Builder builder =
        RobotSimulationConfig.builder()
            .withYassSwerve(wheel, mass.in(Kilograms), trackWidth.in(Meters))
            .withWheelRadiusMeters(wheelRadius.in(Meters))
            .withCenterOfMassHeightMeters(centerOfMassHeight.in(Meters))
            .withDriveMotor(BrushlessMotorPreset.of(driveMotor, getMotorThermal()))
            .withDriveGearRatio(gearing)
            .withDriveCurrentLimits(statorCurrentLimit.in(Amps), supplyCurrentLimit.in(Amps))
            .withBrownoutVoltageVolts(brownoutVoltage.in(Volts))
            .withBatteryPack(battery)
            .withImu(imu)
            .withGamePieceVariation(gamePieceVariation)
            .withDeterministicSeed(seed);
    getDriveAdapters().forEach(builder::withHardwareAdapter);
    return builder.build();
  }

  private static <T> T requireValue(final String method, final @Nullable T value) {
    if (value == null) {
      throw new RobotSimConfigurationException(method, "needs a value, but got null");
    }
    return value;
  }

  private static void requirePositive(
      final String method, final double value, final String unitName) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new RobotSimConfigurationException(
          method, "needs a finite value above zero, but got " + value + " " + unitName);
    }
  }
}
