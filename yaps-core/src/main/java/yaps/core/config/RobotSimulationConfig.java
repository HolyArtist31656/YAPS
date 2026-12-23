// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.electrical.LeadAcidBatteryModel;
import yaps.core.electrical.LeadAcidBatteryPreset;
import yaps.core.field.StandardArenaFieldProvider;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.sensors.BodyFrameImuPreset;
import yaps.spi.HardwareSimulationAdapter;

/**
 * Immutable robot simulation configuration built via a YAMS-style fluent {@link Builder}.
 *
 * @param seasonFieldIdentifier permanent season field package slug
 * @param vendorProfile drivetrain vendor stack profile
 * @param wheelPreset swerve tire-to-carpet preset
 * @param chassisMassKilograms total competition robot mass in kilograms
 * @param trackWidthMeters left-to-right swerve module spacing in meters
 * @param driveMotorPreset brushless drive motor thermal/electrical preset
 * @param imuPreset 6-axis IMU noise and bias preset
 * @param deterministicSeed fixed PRNG seed for bit-exact replay
 * @param adapters immutable list of registered hardware simulation adapters
 * @param driveStatorCurrentLimitAmps per-motor drive stator current limit in amps
 * @param driveSupplyCurrentLimitAmps per-motor drive supply current limit in amps
 * @param brownoutVoltageVolts battery brownout cutoff voltage in volts
 * @param driveGearRatio drive motor turns per wheel turn
 * @param wheelRadiusMeters effective drive wheel radius in meters
 * @param batteryPack battery pack electrical preset
 * @param gamePieceVariation ball-to-ball variation of arena game pieces
 * @param centerOfMassHeightMeters height of the robot center of mass above the carpet in meters
 * @deprecated Use {@link RobotSimConfig}. It takes WPILib units, needs no {@code build()}, and sets
 *     the wheel radius when you select a wheel.
 */
@Deprecated
public record RobotSimulationConfig(
    String seasonFieldIdentifier,
    DrivetrainVendorProfile vendorProfile,
    SwerveWheelPreset wheelPreset,
    double chassisMassKilograms,
    double trackWidthMeters,
    BrushlessMotorPreset driveMotorPreset,
    BodyFrameImuPreset imuPreset,
    long deterministicSeed,
    List<HardwareSimulationAdapter> adapters,
    double driveStatorCurrentLimitAmps,
    double driveSupplyCurrentLimitAmps,
    double brownoutVoltageVolts,
    double driveGearRatio,
    double wheelRadiusMeters,
    LeadAcidBatteryPreset batteryPack,
    GamePieceVariationSpec gamePieceVariation,
    double centerOfMassHeightMeters) {

  /** Default per-motor drive stator current limit (amps). */
  public static final double DEFAULT_DRIVE_STATOR_CURRENT_LIMIT_AMPS = 80.0;

  /** Default per-motor drive supply current limit (amps). */
  public static final double DEFAULT_DRIVE_SUPPLY_CURRENT_LIMIT_AMPS = 60.0;

  /** Default SystemCore brownout voltage threshold (volts). */
  public static final double DEFAULT_BROWNOUT_VOLTAGE_VOLTS =
      LeadAcidBatteryModel.DEFAULT_BROWNOUT_VOLTAGE_VOLTS;

  /** Default drive gear ratio (SDS MK4 and MK4i L2). */
  public static final double DEFAULT_DRIVE_GEAR_RATIO = 6.75;

  /** Default drive wheel radius (4 in wheel) in meters. */
  public static final double DEFAULT_WHEEL_RADIUS_METERS = 0.0508;

  /** Default height of the robot center of mass above the carpet in meters. */
  public static final double DEFAULT_CENTER_OF_MASS_HEIGHT_METERS = 0.154;

  /** Validates all physical bounds and defensively copies registered adapters. */
  public RobotSimulationConfig {
    Objects.requireNonNull(seasonFieldIdentifier, "seasonFieldIdentifier must not be null");
    Objects.requireNonNull(vendorProfile, "vendorProfile must not be null");
    Objects.requireNonNull(wheelPreset, "wheelPreset must not be null");
    Objects.requireNonNull(driveMotorPreset, "driveMotorPreset must not be null");
    Objects.requireNonNull(imuPreset, "imuPreset must not be null");
    Objects.requireNonNull(adapters, "adapters must not be null");
    Objects.requireNonNull(batteryPack, "batteryPack must not be null");
    Objects.requireNonNull(gamePieceVariation, "gamePieceVariation must not be null");
    if (seasonFieldIdentifier.isBlank()) {
      throw new IllegalArgumentException("seasonFieldIdentifier must not be blank");
    }
    if (!Double.isFinite(chassisMassKilograms) || chassisMassKilograms <= 0.0) {
      throw new IllegalArgumentException("chassisMassKilograms must be finite and > 0");
    }
    if (!Double.isFinite(trackWidthMeters) || trackWidthMeters <= 0.0) {
      throw new IllegalArgumentException("trackWidthMeters must be finite and > 0");
    }
    if (!Double.isFinite(driveStatorCurrentLimitAmps) || driveStatorCurrentLimitAmps <= 0.0) {
      throw new IllegalArgumentException("driveStatorCurrentLimitAmps must be finite and > 0");
    }
    if (!Double.isFinite(driveSupplyCurrentLimitAmps) || driveSupplyCurrentLimitAmps <= 0.0) {
      throw new IllegalArgumentException("driveSupplyCurrentLimitAmps must be finite and > 0");
    }
    if (!Double.isFinite(brownoutVoltageVolts) || brownoutVoltageVolts < 0.0) {
      throw new IllegalArgumentException("brownoutVoltageVolts must be finite and >= 0");
    }
    if (!Double.isFinite(driveGearRatio) || driveGearRatio <= 0.0) {
      throw new IllegalArgumentException("driveGearRatio must be finite and > 0");
    }
    if (!Double.isFinite(wheelRadiusMeters) || wheelRadiusMeters <= 0.0) {
      throw new IllegalArgumentException("wheelRadiusMeters must be finite and > 0");
    }
    if (!Double.isFinite(centerOfMassHeightMeters) || centerOfMassHeightMeters <= 0.0) {
      throw new IllegalArgumentException("centerOfMassHeightMeters must be finite and > 0");
    }
    adapters = List.copyOf(adapters);
  }

  /**
   * Backward-compatible constructor using the default drive gearing, battery pack and center of
   * mass height, without game piece variation.
   *
   * @param seasonFieldIdentifier permanent season field package slug
   * @param vendorProfile drivetrain vendor stack profile
   * @param wheelPreset swerve tire-to-carpet preset
   * @param chassisMassKilograms total competition robot mass in kilograms
   * @param trackWidthMeters left-to-right swerve module spacing in meters
   * @param driveMotorPreset brushless drive motor thermal/electrical preset
   * @param imuPreset 6-axis IMU noise and bias preset
   * @param deterministicSeed fixed PRNG seed for bit-exact replay
   * @param adapters immutable list of registered hardware simulation adapters
   * @param driveStatorCurrentLimitAmps per-motor drive stator current limit in amps
   * @param driveSupplyCurrentLimitAmps per-motor drive supply current limit in amps
   * @param brownoutVoltageVolts battery brownout cutoff voltage in volts
   */
  public RobotSimulationConfig(
      final String seasonFieldIdentifier,
      final DrivetrainVendorProfile vendorProfile,
      final SwerveWheelPreset wheelPreset,
      final double chassisMassKilograms,
      final double trackWidthMeters,
      final BrushlessMotorPreset driveMotorPreset,
      final BodyFrameImuPreset imuPreset,
      final long deterministicSeed,
      final List<HardwareSimulationAdapter> adapters,
      final double driveStatorCurrentLimitAmps,
      final double driveSupplyCurrentLimitAmps,
      final double brownoutVoltageVolts) {
    this(
        seasonFieldIdentifier,
        vendorProfile,
        wheelPreset,
        chassisMassKilograms,
        trackWidthMeters,
        driveMotorPreset,
        imuPreset,
        deterministicSeed,
        adapters,
        driveStatorCurrentLimitAmps,
        driveSupplyCurrentLimitAmps,
        brownoutVoltageVolts,
        DEFAULT_DRIVE_GEAR_RATIO,
        DEFAULT_WHEEL_RADIUS_METERS,
        LeadAcidBatteryPreset.COMPETITION,
        GamePieceVariationSpec.none(),
        DEFAULT_CENTER_OF_MASS_HEIGHT_METERS);
  }

  /**
   * Backward-compatible constructor using default FRC current limits and brownout voltage.
   *
   * @param seasonFieldIdentifier permanent season field package slug
   * @param vendorProfile drivetrain vendor stack profile
   * @param wheelPreset swerve tire-to-carpet preset
   * @param chassisMassKilograms total competition robot mass in kilograms
   * @param trackWidthMeters left-to-right swerve module spacing in meters
   * @param driveMotorPreset brushless drive motor thermal/electrical preset
   * @param imuPreset 6-axis IMU noise and bias preset
   * @param deterministicSeed fixed PRNG seed for bit-exact replay
   * @param adapters immutable list of registered hardware simulation adapters
   */
  public RobotSimulationConfig(
      final String seasonFieldIdentifier,
      final DrivetrainVendorProfile vendorProfile,
      final SwerveWheelPreset wheelPreset,
      final double chassisMassKilograms,
      final double trackWidthMeters,
      final BrushlessMotorPreset driveMotorPreset,
      final BodyFrameImuPreset imuPreset,
      final long deterministicSeed,
      final List<HardwareSimulationAdapter> adapters) {
    this(
        seasonFieldIdentifier,
        vendorProfile,
        wheelPreset,
        chassisMassKilograms,
        trackWidthMeters,
        driveMotorPreset,
        imuPreset,
        deterministicSeed,
        adapters,
        DEFAULT_DRIVE_STATOR_CURRENT_LIMIT_AMPS,
        DEFAULT_DRIVE_SUPPLY_CURRENT_LIMIT_AMPS,
        DEFAULT_BROWNOUT_VOLTAGE_VOLTS);
  }

  /**
   * Computes the wheel surface speed at which the drive motors reach their free speed at nominal
   * voltage.
   *
   * @return drive free speed in m/s
   */
  public double driveFreeSpeedMps() {
    return driveMotorPreset.freeSpeedRadPerSec() / driveGearRatio * wheelRadiusMeters;
  }

  /**
   * Starts a fluent YAMS-style simulation configuration builder with competition defaults.
   *
   * @return new mutable builder instance
   */
  public static Builder builder() {
    return new Builder();
  }

  /** Fluent builder for {@link RobotSimulationConfig}. */
  public static final class Builder {

    private String seasonFieldIdentifier = StandardArenaFieldProvider.SEASON_ID;
    private DrivetrainVendorProfile vendorProfile = DrivetrainVendorProfile.YASS_SWERVE;
    private SwerveWheelPreset wheelPreset = SwerveWheelPreset.BILLET_BLUE_NITRILE;
    private double chassisMassKilograms = 56.0;
    private double trackWidthMeters = 0.60;
    private BrushlessMotorPreset driveMotorPreset = BrushlessMotorPreset.KRAKEN_X60_FOC;
    private BodyFrameImuPreset imuPreset = BodyFrameImuPreset.PIGEON_TWO;
    private long deterministicSeed = 2026L;
    private final List<HardwareSimulationAdapter> adapters = new ArrayList<>();
    private double driveStatorCurrentLimitAmps = DEFAULT_DRIVE_STATOR_CURRENT_LIMIT_AMPS;
    private double driveSupplyCurrentLimitAmps = DEFAULT_DRIVE_SUPPLY_CURRENT_LIMIT_AMPS;
    private double brownoutVoltageVolts = DEFAULT_BROWNOUT_VOLTAGE_VOLTS;
    private double driveGearRatio = DEFAULT_DRIVE_GEAR_RATIO;
    private double wheelRadiusMeters = DEFAULT_WHEEL_RADIUS_METERS;
    private LeadAcidBatteryPreset batteryPack = LeadAcidBatteryPreset.COMPETITION;
    private GamePieceVariationSpec gamePieceVariation = GamePieceVariationSpec.none();
    private double centerOfMassHeightMeters = DEFAULT_CENTER_OF_MASS_HEIGHT_METERS;

    private Builder() {}

    /**
     * Selects the season field package by its permanent {@code ServiceLoader} identifier.
     *
     * @param fieldIdentifier lowercase field package slug
     * @return this builder
     */
    public Builder withSeasonField(final String fieldIdentifier) {
      this.seasonFieldIdentifier = Objects.requireNonNull(fieldIdentifier, "fieldIdentifier");
      return this;
    }

    /**
     * Configures a YASS (YAGSL/YAMS) swerve drivetrain profile.
     *
     * @param wheel swerve wheel tire-carpet preset
     * @param massKg total chassis mass in kilograms
     * @param trackMeters swerve track width in meters
     * @return this builder
     */
    public Builder withYassSwerve(
        final SwerveWheelPreset wheel, final double massKg, final double trackMeters) {
      this.vendorProfile = DrivetrainVendorProfile.YASS_SWERVE;
      this.wheelPreset = Objects.requireNonNull(wheel, "wheel");
      this.chassisMassKilograms = massKg;
      this.trackWidthMeters = trackMeters;
      return this;
    }

    /**
     * Configures a CTRE Phoenix swerve drivetrain profile with CAN FD timing.
     *
     * @param wheel swerve wheel tire-carpet preset
     * @param massKg total chassis mass in kilograms
     * @param trackMeters swerve track width in meters
     * @return this builder
     */
    public Builder withPhoenixSwerve(
        final SwerveWheelPreset wheel, final double massKg, final double trackMeters) {
      this.vendorProfile = DrivetrainVendorProfile.PHOENIX_SWERVE;
      this.wheelPreset = Objects.requireNonNull(wheel, "wheel");
      this.chassisMassKilograms = massKg;
      this.trackWidthMeters = trackMeters;
      return this;
    }

    /**
     * Configures a REV Robotics SPARK swerve drivetrain profile.
     *
     * @param wheel swerve wheel tire-carpet preset
     * @param massKg total chassis mass in kilograms
     * @param trackMeters swerve track width in meters
     * @return this builder
     */
    public Builder withRevSwerve(
        final SwerveWheelPreset wheel, final double massKg, final double trackMeters) {
      this.vendorProfile = DrivetrainVendorProfile.REV_SWERVE;
      this.wheelPreset = Objects.requireNonNull(wheel, "wheel");
      this.chassisMassKilograms = massKg;
      this.trackWidthMeters = trackMeters;
      return this;
    }

    /**
     * Selects the drive motor electro-thermal preset.
     *
     * @param motor brushless motor preset
     * @return this builder
     */
    public Builder withDriveMotor(final BrushlessMotorPreset motor) {
      this.driveMotorPreset = Objects.requireNonNull(motor, "motor");
      return this;
    }

    /**
     * Selects the 6-axis IMU noise and bias preset.
     *
     * @param imu IMU preset
     * @return this builder
     */
    public Builder withImu(final BodyFrameImuPreset imu) {
      this.imuPreset = Objects.requireNonNull(imu, "imu");
      return this;
    }

    /**
     * Sets the fixed PRNG seed governing all stochastic sensor models and the game piece variation,
     * for replay determinism.
     *
     * @param seed fixed 64-bit seed
     * @return this builder
     */
    public Builder withDeterministicSeed(final long seed) {
      this.deterministicSeed = seed;
      return this;
    }

    /**
     * Registers a hardware simulation adapter.
     *
     * <p>{@code YapsWorld} reads its voltage at 1 kHz and publishes rotor state to it at 250 Hz.
     * The first four adapters drive the front left, front right, back left and back right modules,
     * in that order. Later ones only observe.
     *
     * @param adapter hardware simulation adapter
     * @return this builder
     */
    public Builder withHardwareAdapter(final HardwareSimulationAdapter adapter) {
      this.adapters.add(Objects.requireNonNull(adapter, "adapter"));
      return this;
    }

    /**
     * Configures per-motor drive stator and supply current limits.
     *
     * @param statorCurrentLimitAmps per-motor stator current limit in amps
     * @param supplyCurrentLimitAmps per-motor supply current limit in amps
     * @return this builder
     */
    public Builder withDriveCurrentLimits(
        final double statorCurrentLimitAmps, final double supplyCurrentLimitAmps) {
      this.driveStatorCurrentLimitAmps = statorCurrentLimitAmps;
      this.driveSupplyCurrentLimitAmps = supplyCurrentLimitAmps;
      return this;
    }

    /**
     * Configures the battery brownout voltage cutoff threshold.
     *
     * @param brownoutVolts brownout cutoff voltage in volts
     * @return this builder
     */
    public Builder withBrownoutVoltageVolts(final double brownoutVolts) {
      this.brownoutVoltageVolts = brownoutVolts;
      return this;
    }

    /**
     * Configures the drive gear ratio.
     *
     * @param motorTurnsPerWheelTurn drive motor turns per wheel turn
     * @return this builder
     */
    public Builder withDriveGearRatio(final double motorTurnsPerWheelTurn) {
      this.driveGearRatio = motorTurnsPerWheelTurn;
      return this;
    }

    /**
     * Configures the drive wheel radius used for wheel speed and drive force.
     *
     * <p>Selecting a wheel preset does not change this value. For a wheel that is not 4 in, pass
     * its {@link SwerveWheelPreset#radiusMeters()} here. The wheel contact spheres of the compliant
     * arena keep their 4 in size.
     *
     * @param radiusMeters effective wheel radius in meters
     * @return this builder
     */
    public Builder withWheelRadiusMeters(final double radiusMeters) {
      this.wheelRadiusMeters = radiusMeters;
      return this;
    }

    /**
     * Selects the battery pack.
     *
     * @param pack battery pack preset
     * @return this builder
     */
    public Builder withBatteryPack(final LeadAcidBatteryPreset pack) {
      this.batteryPack = Objects.requireNonNull(pack, "pack");
      return this;
    }

    /**
     * Selects the ball-to-ball variation of arena game pieces. The default is {@link
     * GamePieceVariationSpec#none()}.
     *
     * <p>Each ball is drawn once, from the deterministic seed, when {@code YapsWorld.createArena}
     * builds the world.
     *
     * @param variation game piece variation
     * @return this builder
     */
    public Builder withGamePieceVariation(final GamePieceVariationSpec variation) {
      this.gamePieceVariation = Objects.requireNonNull(variation, "variation");
      return this;
    }

    /**
     * Configures how high the robot center of mass sits above the carpet, with bumpers and battery.
     *
     * <p>A higher value moves more load between the wheels when the robot accelerates or brakes. A
     * robot tips once {@code friction * height} exceeds half its wheel stance. The value applies to
     * every robot of the world.
     *
     * @param heightMeters center of mass height in meters
     * @return this builder
     */
    public Builder withCenterOfMassHeightMeters(final double heightMeters) {
      this.centerOfMassHeightMeters = heightMeters;
      return this;
    }

    /**
     * Builds and validates an immutable {@link RobotSimulationConfig}.
     *
     * @return validated simulation configuration
     */
    public RobotSimulationConfig build() {
      return new RobotSimulationConfig(
          seasonFieldIdentifier,
          vendorProfile,
          wheelPreset,
          chassisMassKilograms,
          trackWidthMeters,
          driveMotorPreset,
          imuPreset,
          deterministicSeed,
          adapters,
          driveStatorCurrentLimitAmps,
          driveSupplyCurrentLimitAmps,
          brownoutVoltageVolts,
          driveGearRatio,
          wheelRadiusMeters,
          batteryPack,
          gamePieceVariation,
          centerOfMassHeightMeters);
    }
  }
}
