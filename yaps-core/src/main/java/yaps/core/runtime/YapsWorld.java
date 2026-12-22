// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import org.jspecify.annotations.Nullable;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.bus.DeterministicCanBus;
import yaps.core.bus.SubstepSimulationScheduler;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.electrical.BrushlessMotorThermalModel;
import yaps.core.electrical.LeadAcidBatteryModel;
import yaps.core.electrical.MotorElectricalState;
import yaps.core.field.SeasonFieldRegistry;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.sensors.AdvantageScopePoseBridge;
import yaps.core.sensors.BodyFrameImuModel;
import yaps.spi.HardwareSimulationAdapter;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldProvider;

/**
 * Unified YAPS simulation runtime wiring MuJoCo 4.1.0 FFM, multi-rate scheduling, 4-module swerve
 * electro-thermal motors, 2-RC Peukert battery sag, 3D projectiles, sensors, and vendor adapters
 * behind a single {@link #stepRobotPeriod()} call.
 */
public final class YapsWorld implements AutoCloseable {

  private static final double AMBIENT_TEMP_CELSIUS = 22.0;
  private static final double SUBSTEP_SECONDS = 0.001;
  private static final double ARENA_STEP_SECONDS = 0.002;
  private static final int MAX_ARENA_ROBOTS = 6;

  private final RobotSimulationConfig config;
  private final SeasonFieldProvider fieldProvider;
  private final @Nullable NativePhysicsBridge nativeBridge;
  private final SubstepSimulationScheduler scheduler;
  private final DeterministicCanBus canBus;
  private final LeadAcidBatteryModel battery;
  private final BrushlessMotorThermalModel[] driveMotors;
  private final MotorElectricalState[] motorStates;
  private final double[] commandedDriveVolts = new double[4];
  private final double[] rotorPositionsRad = new double[4];
  private final double[] rotorVelocitiesRadPerSec = new double[4];
  private final double driveGearRatio;
  private final double wheelRadiusMeters;
  private final double driveVoltsPerMps;
  private final double maxTractionNewtons;
  private final BodyFrameImuModel imuModel;
  private final ProjectileAerodynamicsModel aerodynamicsModel;
  private final AdvantageScopePoseBridge poseBridge;
  private final List<ProjectileAerodynamicsModel.ProjectileFlightState> projectiles =
      new ArrayList<>();

  private double robotXMeters;
  private double robotYMeters;
  private double robotZMeters;
  private double robotVxMps;
  private double robotVyMps;
  private double robotVzMps;
  private double robotWxRps;
  private double robotWyRps;
  private double robotWzRps;
  // Chassis motion at the last physics step, differentiated for the IMU accelerometer.
  private double imuPreviousVxMps;
  private double imuPreviousVyMps;
  private double imuPreviousVzMps;
  private double chassisAccelXMpsSq;
  private double chassisAccelYMpsSq;
  private double chassisAccelZMpsSq;
  private boolean holonomicMode;
  private double targetVxWorldMps;
  private double targetVyWorldMps;
  private double targetOmegaRadPerSec;
  private double robotQw = 1.0;
  private double robotQx;
  private double robotQy;
  private double robotQz;
  private double lastBusVoltageVolts;
  private double lastTotalCurrentAmps;
  private double lastPeakMotorTempCelsius = AMBIENT_TEMP_CELSIUS;
  private BodyFrameImuModel.ImuSample lastImuSample;
  private final int robotCount;
  private final double[] extraX;
  private final double[] extraY;
  private final double[] extraZ;
  private final double[] extraQw;
  private final double[] extraQx;
  private final double[] extraQy;
  private final double[] extraQz;
  private final double[] extraVx;
  private final double[] extraVy;
  private final double[] extraWz;
  private final double[] extraTargetVx;
  private final double[] extraTargetVy;
  private final double[] extraTargetOmega;

  /**
   * Static arena box obstacle.
   *
   * @param minX minX
   * @param minY minY
   * @param maxX maxX
   * @param maxY maxY
   * @param heightMeters height
   */
  public record ArenaObstacle(
      double minX, double minY, double maxX, double maxY, double heightMeters) {}

  private final int gamePieceCount;
  private final double gamePieceRadiusMeters;
  private final boolean[] gpActive;
  private final double[] gpX, gpY, gpZ, gpVx, gpVy, gpVz;
  private final List<AdvantageScopePoseBridge.TelemetryPose> flexPanels = new ArrayList<>();
  private double[] flexRestX = new double[0],
      flexRestY = new double[0],
      flexRestQw = new double[0],
      flexRestQx = new double[0],
      flexRestQy = new double[0],
      flexRestQz = new double[0];
  private double maxPerimFlexM, maxFunnelFlexDeg;
  private boolean closed;
  private int arenaSubstepTick;

  private YapsWorld(
      final RobotSimulationConfig config,
      final SeasonFieldProvider fieldProvider,
      final @Nullable NativePhysicsBridge nativeBridge,
      final int robotCount) {
    this(config, fieldProvider, nativeBridge, robotCount, 0, 0.075);
  }

  private YapsWorld(
      final RobotSimulationConfig config,
      final SeasonFieldProvider fieldProvider,
      final @Nullable NativePhysicsBridge nativeBridge,
      final int robotCount,
      final int gamePieceCount,
      final double gamePieceRadiusMeters) {
    this.gamePieceCount = gamePieceCount;
    this.gamePieceRadiusMeters = gamePieceRadiusMeters;
    this.gpActive = new boolean[gamePieceCount];
    this.gpX = new double[gamePieceCount];
    this.gpY = new double[gamePieceCount];
    this.gpZ = new double[gamePieceCount];
    this.gpVx = new double[gamePieceCount];
    this.gpVy = new double[gamePieceCount];
    this.gpVz = new double[gamePieceCount];
    this.config = config;
    this.robotCount = robotCount;
    this.extraX = new double[robotCount];
    this.extraY = new double[robotCount];
    this.extraZ = new double[robotCount];
    this.extraQw = new double[robotCount];
    this.extraQx = new double[robotCount];
    this.extraQy = new double[robotCount];
    this.extraQz = new double[robotCount];
    this.extraVx = new double[robotCount];
    this.extraVy = new double[robotCount];
    this.extraWz = new double[robotCount];
    this.extraTargetVx = new double[robotCount];
    this.extraTargetVy = new double[robotCount];
    this.extraTargetOmega = new double[robotCount];
    this.fieldProvider = fieldProvider;
    this.nativeBridge = nativeBridge;
    this.scheduler = new SubstepSimulationScheduler();
    this.canBus =
        new DeterministicCanBus(config.vendorProfile().defaultCanBus(), config.deterministicSeed());
    this.battery = new LeadAcidBatteryModel(config.batteryPack(), AMBIENT_TEMP_CELSIUS);
    this.driveGearRatio = config.driveGearRatio();
    this.wheelRadiusMeters = config.wheelRadiusMeters();
    this.driveVoltsPerMps =
        config.driveMotorPreset().nominalVoltageVolts() / config.driveFreeSpeedMps();
    this.maxTractionNewtons =
        config.wheelPreset().staticFrictionLongitudinal()
            * config.chassisMassKilograms()
            * BodyFrameImuModel.STANDARD_GRAVITY_MPS2;
    this.driveMotors = new BrushlessMotorThermalModel[4];
    this.motorStates = new MotorElectricalState[4];
    for (int i = 0; i < 4; i++) {
      this.driveMotors[i] =
          new BrushlessMotorThermalModel(
              config.driveMotorPreset(),
              config.driveStatorCurrentLimitAmps(),
              config.driveSupplyCurrentLimitAmps(),
              AMBIENT_TEMP_CELSIUS);
      this.motorStates[i] = new MotorElectricalState();
    }
    this.imuModel = new BodyFrameImuModel(config.imuPreset(), config.deterministicSeed());
    this.aerodynamicsModel =
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FOAM_SPHERE);
    SeasonFieldManifest manifest = fieldProvider.manifest();
    this.poseBridge =
        new AdvantageScopePoseBridge(manifest.fieldLengthMeters(), manifest.fieldWidthMeters());
    this.robotXMeters = 2.0;
    this.robotYMeters = 0.5 * manifest.fieldWidthMeters();
    this.robotZMeters = 0.25;
    double[][] spawns = defaultSpawnPositions(manifest);
    for (int i = 0; i < robotCount; i++) {
      this.extraX[i] = spawns[i][0];
      this.extraY[i] = spawns[i][1];
      this.extraZ[i] = 0.25;
      this.extraQw[i] = 1.0;
    }
    this.lastBusVoltageVolts = battery.terminalVoltageVolts();
    this.lastImuSample =
        new BodyFrameImuModel.ImuSample(
            0.0, 0.0, BodyFrameImuModel.STANDARD_GRAVITY_MPS2, 0.0, 0.0, 0.0);
  }

  /**
   * Commands a world-frame holonomic swerve chassis velocity target (NWU) tracked through the
   * traction-limited MuJoCo wrench and coupled electrical/thermal motor model.
   *
   * @param vxWorldMps target world-frame +X velocity in m/s
   * @param vyWorldMps target world-frame +Y velocity in m/s
   * @param omegaRadPerSec target yaw angular velocity in rad/s (CCW positive)
   */
  public void setHolonomicDriveTarget(
      final double vxWorldMps, final double vyWorldMps, final double omegaRadPerSec) {
    holonomicMode = true;
    targetVxWorldMps = requireFinite(vxWorldMps, "vxWorldMps");
    targetVyWorldMps = requireFinite(vyWorldMps, "vyWorldMps");
    targetOmegaRadPerSec = requireFinite(omegaRadPerSec, "omegaRadPerSec");
  }

  /**
   * Synchronizes the 2D robot chassis pose across JVM state and native MuJoCo.
   *
   * @param xMeters world-frame X position in meters
   * @param yMeters world-frame Y position in meters
   * @param yawRad world-frame yaw angle in radians (CCW positive)
   */
  public void setRobotPose(final double xMeters, final double yMeters, final double yawRad) {
    setRobotPose(xMeters, yMeters, robotZMeters, yawRad, false);
  }

  /**
   * Synchronizes the 3D robot chassis pose across JVM state and native MuJoCo.
   *
   * @param xMeters world-frame X position in meters
   * @param yMeters world-frame Y position in meters
   * @param zMeters world-frame Z position in meters
   * @param yawRad world-frame yaw angle in radians (CCW positive)
   * @param zeroVelocity whether to zero linear and angular chassis velocities
   */
  public void setRobotPose(
      final double xMeters,
      final double yMeters,
      final double zMeters,
      final double yawRad,
      final boolean zeroVelocity) {
    robotXMeters = requireFinite(xMeters, "xMeters");
    robotYMeters = requireFinite(yMeters, "yMeters");
    robotZMeters = requireFinite(zMeters, "zMeters");
    double halfYaw = 0.5 * requireFinite(yawRad, "yawRad");
    robotQw = Math.cos(halfYaw);
    robotQx = 0.0;
    robotQy = 0.0;
    robotQz = Math.sin(halfYaw);
    if (zeroVelocity) {
      robotVxMps = 0.0;
      robotVyMps = 0.0;
      robotVzMps = 0.0;
      robotWxRps = 0.0;
      robotWyRps = 0.0;
      robotWzRps = 0.0;
      // A teleport is not an acceleration, so the IMU must not see the velocity jump.
      imuPreviousVxMps = 0.0;
      imuPreviousVyMps = 0.0;
      imuPreviousVzMps = 0.0;
      chassisAccelXMpsSq = 0.0;
      chassisAccelYMpsSq = 0.0;
      chassisAccelZMpsSq = 0.0;
      for (int i = 0; i < 4; i++) {
        rotorVelocitiesRadPerSec[i] = 0.0;
      }
    }
    if (nativeBridge != null && nativeBridge.isMujocoEnabled()) {
      nativeBridge.setBodyPose(
          0,
          robotXMeters,
          robotYMeters,
          robotZMeters,
          robotQw,
          robotQx,
          robotQy,
          robotQz,
          zeroVelocity);
    }
  }

  /**
   * Returns whether the battery bus voltage is currently at or below the brownout threshold.
   *
   * @return {@code true} when browned out
   */
  public boolean isBrownedOut() {
    return lastBusVoltageVolts <= config.brownoutVoltageVolts();
  }

  /**
   * Creates a live YAPS simulation world backed by the native MuJoCo 4.1.0 FFM shared library.
   *
   * @param config validated robot simulation configuration
   * @param nativeLibraryPath absolute path to {@code libyaps_native.so} / {@code .dll} / {@code
   *     .dylib}
   * @return initialized live {@link YapsWorld} instance
   */
  public static YapsWorld create(final RobotSimulationConfig config, final Path nativeLibraryPath) {
    return createMultiRobot(config, nativeLibraryPath, 1);
  }

  /**
   * Creates a live multi-robot YAPS simulation world (1 to 6 robots) backed by native MuJoCo 4.1.0
   * so alliance and opponent bumper collisions resolve directly in 3D rigid-body physics.
   *
   * @param config validated robot simulation configuration
   * @param nativeLibraryPath absolute path to {@code libyaps_native.so} / {@code .dll} / {@code
   *     .dylib}
   * @param robotCount number of simulated robots in {@code [1, 6]}
   * @return initialized multi-robot {@link YapsWorld} instance
   */
  public static YapsWorld createMultiRobot(
      final RobotSimulationConfig config, final Path nativeLibraryPath, final int robotCount) {
    Objects.requireNonNull(config, "config must not be null");
    Objects.requireNonNull(nativeLibraryPath, "nativeLibraryPath must not be null");
    validateRobotCount(robotCount);
    SeasonFieldProvider provider = resolveFieldProvider(config.seasonFieldIdentifier());
    SimulationWorldConfig nativeConfig =
        new SimulationWorldConfig(
            SimulationWorldConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED,
            SUBSTEP_SECONDS,
            config.deterministicSeed(),
            64,
            32);
    NativePhysicsBridge bridge = NativePhysicsBridge.open(nativeLibraryPath, nativeConfig);
    try {
      bridge.loadMjcf(
          buildRobotArenaMjcf(config.chassisMassKilograms(), provider.manifest(), robotCount));
      return new YapsWorld(config, provider, bridge, robotCount);
    } catch (RuntimeException ex) {
      bridge.close();
      throw ex;
    }
  }

  /**
   * Creates a pure-JVM headless YAPS simulation world without loading a native MuJoCo library.
   *
   * @param config validated robot simulation configuration
   * @return initialized headless {@link YapsWorld} instance
   */
  public static YapsWorld createHeadless(final RobotSimulationConfig config) {
    return createHeadlessMultiRobot(config, 1);
  }

  /**
   * Creates a pure-JVM headless multi-robot YAPS simulation world (1 to 6 robots).
   *
   * @param config validated robot simulation configuration
   * @param robotCount number of simulated robots in {@code [1, 6]}
   * @return initialized headless {@link YapsWorld} instance
   */
  public static YapsWorld createHeadlessMultiRobot(
      final RobotSimulationConfig config, final int robotCount) {
    Objects.requireNonNull(config, "config must not be null");
    validateRobotCount(robotCount);
    SeasonFieldProvider provider = resolveFieldProvider(config.seasonFieldIdentifier());
    return new YapsWorld(config, provider, null, robotCount);
  }

  /**
   * Returns the number of active robot chassis bodies in this arena ({@code 1..6}).
   *
   * @return active robot count
   */
  public int robotCount() {
    return robotCount;
  }

  /**
   * Commands a world-frame holonomic velocity target for any arena robot {@code 0..robotCount-1}.
   *
   * @param robotIndex zero-based robot index
   * @param vxWorldMps target world X velocity in m/s
   * @param vyWorldMps target world Y velocity in m/s
   * @param omegaRadPerSec target yaw angular velocity in rad/s
   */
  public void setRobotHolonomicDriveTarget(
      final int robotIndex,
      final double vxWorldMps,
      final double vyWorldMps,
      final double omegaRadPerSec) {
    validateRobotIndex(robotIndex);
    if (robotIndex == 0) {
      setHolonomicDriveTarget(vxWorldMps, vyWorldMps, omegaRadPerSec);
      return;
    }
    extraTargetVx[robotIndex] = requireFinite(vxWorldMps, "vxWorldMps");
    extraTargetVy[robotIndex] = requireFinite(vyWorldMps, "vyWorldMps");
    extraTargetOmega[robotIndex] = requireFinite(omegaRadPerSec, "omegaRadPerSec");
  }

  /**
   * Synchronizes the 3D pose of any arena robot {@code 0..robotCount-1} across JVM and MuJoCo.
   *
   * @param robotIndex zero-based robot index
   * @param xMeters world X position in meters
   * @param yMeters world Y position in meters
   * @param zMeters world Z position in meters
   * @param yawRad world yaw angle in radians
   * @param zeroVelocity whether to zero linear and angular velocities
   */
  public void setRobotPose(
      final int robotIndex,
      final double xMeters,
      final double yMeters,
      final double zMeters,
      final double yawRad,
      final boolean zeroVelocity) {
    validateRobotIndex(robotIndex);
    if (robotIndex == 0) {
      setRobotPose(xMeters, yMeters, zMeters, yawRad, zeroVelocity);
      return;
    }
    double x = requireFinite(xMeters, "xMeters");
    double y = requireFinite(yMeters, "yMeters");
    double z = requireFinite(zMeters, "zMeters");
    double halfYaw = 0.5 * requireFinite(yawRad, "yawRad");
    double qw = Math.cos(halfYaw);
    double qz = Math.sin(halfYaw);
    extraX[robotIndex] = x;
    extraY[robotIndex] = y;
    extraZ[robotIndex] = z;
    extraQw[robotIndex] = qw;
    extraQx[robotIndex] = 0.0;
    extraQy[robotIndex] = 0.0;
    extraQz[robotIndex] = qz;
    if (zeroVelocity) {
      extraVx[robotIndex] = 0.0;
      extraVy[robotIndex] = 0.0;
      extraWz[robotIndex] = 0.0;
    }
    if (nativeBridge != null && nativeBridge.isMujocoEnabled()) {
      nativeBridge.setBodyPose(robotIndex, x, y, z, qw, 0.0, 0.0, qz, zeroVelocity);
    }
  }

  /**
   * Returns the latest Blue-origin 3D telemetry pose for the specified arena robot.
   *
   * @param robotIndex zero-based robot index
   * @return Blue-origin telemetry pose
   */
  public AdvantageScopePoseBridge.TelemetryPose robotPoseBlueOrigin(final int robotIndex) {
    validateRobotIndex(robotIndex);
    if (robotIndex == 0) {
      return new AdvantageScopePoseBridge.TelemetryPose(
          robotXMeters, robotYMeters, robotZMeters, robotQw, robotQx, robotQy, robotQz);
    }
    return new AdvantageScopePoseBridge.TelemetryPose(
        extraX[robotIndex],
        extraY[robotIndex],
        extraZ[robotIndex],
        extraQw[robotIndex],
        extraQx[robotIndex],
        extraQy[robotIndex],
        extraQz[robotIndex]);
  }

  /**
   * Sets the commanded voltage for all four swerve drive modules (FL, FR, BL, BR).
   *
   * @param frontLeftVolts front-left drive motor voltage
   * @param frontRightVolts front-right drive motor voltage
   * @param backLeftVolts back-left drive motor voltage
   * @param backRightVolts back-right drive motor voltage
   */
  public void setDriveModuleVoltages(
      final double frontLeftVolts,
      final double frontRightVolts,
      final double backLeftVolts,
      final double backRightVolts) {
    holonomicMode = false;
    commandedDriveVolts[0] = requireFinite(frontLeftVolts, "frontLeftVolts");
    commandedDriveVolts[1] = requireFinite(frontRightVolts, "frontRightVolts");
    commandedDriveVolts[2] = requireFinite(backLeftVolts, "backLeftVolts");
    commandedDriveVolts[3] = requireFinite(backRightVolts, "backRightVolts");
  }

  /**
   * Spawns a 3D spinning projectile tracked by {@link ProjectileAerodynamicsModel#stepRk4}.
   *
   * @param initialState initial 3D position, linear velocity, and spin vector
   */
  public void launchProjectile(
      final ProjectileAerodynamicsModel.ProjectileFlightState initialState) {
    projectiles.add(Objects.requireNonNull(initialState, "initialState must not be null"));
  }

  /**
   * Returns the loaded season field manifest.
   *
   * @return immutable season field manifest
   */
  public SeasonFieldManifest fieldManifest() {
    return fieldProvider.manifest();
  }

  /**
   * Returns the deterministic CAN bus model attached to this world.
   *
   * @return deterministic CAN bus instance
   */
  public DeterministicCanBus canBus() {
    return canBus;
  }

  /**
   * Returns the IMU sample of the latest 1 kHz substep of robot 0.
   *
   * <p>A {@link HardwareSimulationAdapter} can call this from its callbacks to read the IMU faster
   * than the 50 Hz {@link YapsWorldSnapshot}.
   *
   * @return latest body-frame IMU sample
   */
  public BodyFrameImuModel.ImuSample latestImuSample() {
    return lastImuSample;
  }

  /**
   * Advances the entire coupled simulation by one 20 ms WPILib robot period (20 inner 1 kHz
   * substeps, 5 odometry ticks at 250 Hz, and 1 robot periodic tick at 50 Hz).
   *
   * @return immutable world telemetry snapshot
   */
  public YapsWorldSnapshot stepRobotPeriod() {
    if (closed) {
      throw new IllegalStateException("YapsWorld has already been closed");
    }

    scheduler.stepRobotPeriod(
        this::stepInnerSubstep,
        simTime -> publishAdapters(simTime),
        simTime -> {
          // 50 Hz robot periodic boundary hook.
        });

    if (nativeBridge != null && nativeBridge.bodyCount() > 0) {
      RigidBodySnapshot chassis = nativeBridge.readBodySnapshot(0);
      robotXMeters = chassis.positionXMeters();
      robotYMeters = chassis.positionYMeters();
      robotZMeters = chassis.positionZMeters();
      robotQw = chassis.quaternionW();
      robotQx = chassis.quaternionX();
      robotQy = chassis.quaternionY();
      robotQz = chassis.quaternionZ();
      for (int i = 0; i < gamePieceCount; i++) {
        int bi = robotCount + i;
        if (bi < nativeBridge.bodyCount()) {
          RigidBodySnapshot g = nativeBridge.readBodySnapshot(bi);
          gpX[i] = g.positionXMeters();
          gpY[i] = g.positionYMeters();
          gpZ[i] = g.positionZMeters();
        }
      }
      flexPanels.clear();
      int fStart = robotCount + gamePieceCount, fN = Math.max(0, nativeBridge.bodyCount() - fStart);
      if (flexRestX.length != fN) {
        flexRestX = new double[fN];
        flexRestY = new double[fN];
        flexRestQw = new double[fN];
        flexRestQx = new double[fN];
        flexRestQy = new double[fN];
        flexRestQz = new double[fN];
        for (int k = 0; k < fN; k++) {
          var b = nativeBridge.readBodySnapshot(fStart + k);
          flexRestX[k] = b.positionXMeters();
          flexRestY[k] = b.positionYMeters();
          flexRestQw[k] = b.quaternionW();
          flexRestQx[k] = b.quaternionX();
          flexRestQy[k] = b.quaternionY();
          flexRestQz[k] = b.quaternionZ();
        }
      }
      double mp = 0.0, mf = 0.0;
      for (int k = 0; k < fN; k++) {
        var b = nativeBridge.readBodySnapshot(fStart + k);
        flexPanels.add(
            new AdvantageScopePoseBridge.TelemetryPose(
                b.positionXMeters(),
                b.positionYMeters(),
                b.positionZMeters(),
                b.quaternionW(),
                b.quaternionX(),
                b.quaternionY(),
                b.quaternionZ()));
        if (k < 4)
          mp =
              Math.max(
                  mp,
                  Math.hypot(
                      b.positionXMeters() - flexRestX[k], b.positionYMeters() - flexRestY[k]));
        else {
          double dot =
              Math.abs(
                  b.quaternionW() * flexRestQw[k]
                      + b.quaternionX() * flexRestQx[k]
                      + b.quaternionY() * flexRestQy[k]
                      + b.quaternionZ() * flexRestQz[k]);
          mf = Math.max(mf, Math.toDegrees(2.0 * Math.acos(Math.min(1.0, dot))));
        }
      }
      maxPerimFlexM = mp;
      maxFunnelFlexDeg = mf;
    }

    AdvantageScopePoseBridge.TelemetryPose bluePose =
        new AdvantageScopePoseBridge.TelemetryPose(
            robotXMeters, robotYMeters, robotZMeters, robotQw, robotQx, robotQy, robotQz);
    AdvantageScopePoseBridge.TelemetryPose centerPose = poseBridge.toCenterOrigin(bluePose);

    int contacts = nativeBridge != null ? nativeBridge.activeContactCount() : 0;
    boolean mujocoActive = nativeBridge != null && nativeBridge.isMujocoEnabled();

    return new YapsWorldSnapshot(
        scheduler.simulatedTimeSeconds(),
        lastBusVoltageVolts,
        lastTotalCurrentAmps,
        lastPeakMotorTempCelsius,
        lastImuSample,
        bluePose,
        centerPose,
        projectiles,
        contacts,
        mujocoActive);
  }

  @Override
  public void close() {
    if (!closed) {
      closed = true;
      if (nativeBridge != null) {
        nativeBridge.close();
      }
    }
  }

  private final double[] moduleForcesNewtons = new double[4];

  private void stepInnerSubstep(final double simTimeSeconds) {
    double totalSupplyCurrent = 6.0;
    double peakTemp = AMBIENT_TEMP_CELSIUS;

    double brownoutCutoff = config.brownoutVoltageVolts();
    double brownoutScale =
        lastBusVoltageVolts <= brownoutCutoff
            ? 0.0
            : (lastBusVoltageVolts < brownoutCutoff + 1.0
                ? (lastBusVoltageVolts - brownoutCutoff)
                : 1.0);
    if (holonomicMode) {
      double planarSpeedMps = Math.hypot(robotVxMps, robotVyMps);
      double wheelRotorRadPerSec = (planarSpeedMps / wheelRadiusMeters) * driveGearRatio;
      double rawDemandForce =
          Math.hypot(
              420.0 * (targetVxWorldMps - robotVxMps) - 18.0 * robotVxMps,
              420.0 * (targetVyWorldMps - robotVyMps) - 18.0 * robotVyMps);
      double backEmfVolts = planarSpeedMps * driveVoltsPerMps;
      double accelVolts = (rawDemandForce / Math.max(1.0, maxTractionNewtons)) * 12.0;
      double equivVolts =
          Math.min(
              12.0,
              Math.max(
                  0.0,
                  backEmfVolts
                      + 0.55 * accelVolts
                      + Math.abs(targetOmegaRadPerSec - robotWzRps) * 0.8));
      for (int i = 0; i < 4; i++) {
        rotorVelocitiesRadPerSec[i] = wheelRotorRadPerSec;
        commandedDriveVolts[i] = equivVolts;
      }
    }
    for (int i = 0; i < 4; i++) {
      driveMotors[i].stepVoltage(
          commandedDriveVolts[i] * brownoutScale,
          lastBusVoltageVolts,
          rotorVelocitiesRadPerSec[i],
          SUBSTEP_SECONDS,
          motorStates[i]);
      totalSupplyCurrent += Math.max(0.0, motorStates[i].supplyCurrentAmps());
      peakTemp = Math.max(peakTemp, motorStates[i].windingTemperatureCelsius());
      double wheelTorqueNm = motorStates[i].shaftTorqueNm() * driveGearRatio;
      moduleForcesNewtons[i] = wheelTorqueNm / wheelRadiusMeters;
    }

    lastTotalCurrentAmps = totalSupplyCurrent;
    lastPeakMotorTempCelsius = peakTemp;
    lastBusVoltageVolts = battery.step(totalSupplyCurrent, SUBSTEP_SECONDS);

    double maxTraction = maxTractionNewtons;
    double rawForwardForce =
        moduleForcesNewtons[0]
            + moduleForcesNewtons[1]
            + moduleForcesNewtons[2]
            + moduleForcesNewtons[3];
    double fxBody = Math.max(-maxTraction, Math.min(maxTraction, rawForwardForce));
    double tzWorld =
        ((moduleForcesNewtons[1] + moduleForcesNewtons[3])
                - (moduleForcesNewtons[0] + moduleForcesNewtons[2]))
            * (0.5 * config.trackWidthMeters());

    double yawRad =
        Math.atan2(
            2.0 * (robotQw * robotQz + robotQx * robotQy),
            1.0 - 2.0 * (robotQy * robotQy + robotQz * robotQz));
    double cosYaw = Math.cos(yawRad);
    double sinYaw = Math.sin(yawRad);
    double physicsStepSeconds = SUBSTEP_SECONDS;

    if (nativeBridge != null && nativeBridge.isMujocoEnabled()) {
      double fxWorld;
      double fyWorld;
      double tzNet;
      if (holonomicMode) {
        double rawFx =
            (420.0 * (targetVxWorldMps - robotVxMps) * brownoutScale) - 18.0 * robotVxMps;
        double rawFy =
            (420.0 * (targetVyWorldMps - robotVyMps) * brownoutScale) - 18.0 * robotVyMps;
        double fMag = Math.hypot(rawFx, rawFy);
        double accelDot = rawFx * robotVxMps + rawFy * robotVyMps;
        double forceCap =
            accelDot >= 0.0
                ? Math.min(maxTraction, Math.max(65.0, Math.abs(rawForwardForce)))
                : maxTraction;
        double scale = fMag > forceCap ? (forceCap / fMag) : 1.0;
        fxWorld = rawFx * scale;
        fyWorld = rawFy * scale;
        double maxYawTorque = forceCap * 0.5 * config.trackWidthMeters();
        double rawTz =
            (140.0 * (targetOmegaRadPerSec - robotWzRps) * brownoutScale) - 8.0 * robotWzRps;
        tzNet = Math.max(-maxYawTorque, Math.min(maxYawTorque, rawTz));
      } else {
        fxWorld = fxBody * cosYaw - 18.0 * robotVxMps;
        fyWorld = fxBody * sinYaw - 18.0 * robotVyMps;
        tzNet = tzWorld - 12.0 * robotWzRps;
      }
      double upZ0 = 1.0 - 2.0 * (robotQx * robotQx + robotQy * robotQy);
      double g0 =
          Math.max(0.0, Math.min(1.0, (upZ0 - 0.65) / 0.25))
              * Math.max(0.0, Math.min(1.0, (0.44 - robotZMeters) / 0.08));
      nativeBridge.setBodyWrench(0, fxWorld * g0, fyWorld * g0, 0.0, 0.0, 0.0, tzNet * g0);
      double maxExtraYawTorque = maxTraction * 0.5 * config.trackWidthMeters();
      for (int r = 1; r < robotCount; r++) {
        double rFx = 420.0 * (extraTargetVx[r] - extraVx[r]) - 18.0 * extraVx[r];
        double rFy = 420.0 * (extraTargetVy[r] - extraVy[r]) - 18.0 * extraVy[r];
        double rMag = Math.hypot(rFx, rFy);
        double rScale = rMag > maxTraction ? (maxTraction / rMag) : 1.0;
        double rTz = 140.0 * (extraTargetOmega[r] - extraWz[r]) - 8.0 * extraWz[r];
        rTz = Math.max(-maxExtraYawTorque, Math.min(maxExtraYawTorque, rTz));
        double upZr = 1.0 - 2.0 * (extraQx[r] * extraQx[r] + extraQy[r] * extraQy[r]);
        double gr =
            Math.max(0.0, Math.min(1.0, (upZr - 0.65) / 0.25))
                * Math.max(0.0, Math.min(1.0, (0.44 - extraZ[r]) / 0.08));
        nativeBridge.setBodyWrench(
            r, rFx * rScale * gr, rFy * rScale * gr, 0.0, 0.0, 0.0, rTz * gr);
      }
      if (gamePieceCount == 0) {
        nativeBridge.step(SUBSTEP_SECONDS);
      } else if ((arenaSubstepTick++ & 1) == 0) {
        physicsStepSeconds = ARENA_STEP_SECONDS;
        nativeBridge.step(ARENA_STEP_SECONDS);
      } else {
        physicsStepSeconds = 0.0;
      }
      int bodies = nativeBridge.bodyCount();
      if (bodies > 0) {
        RigidBodySnapshot chassis = nativeBridge.readBodySnapshot(0);
        robotXMeters = chassis.positionXMeters();
        robotYMeters = chassis.positionYMeters();
        robotZMeters = chassis.positionZMeters();
        robotQw = chassis.quaternionW();
        robotQx = chassis.quaternionX();
        robotQy = chassis.quaternionY();
        robotQz = chassis.quaternionZ();
        robotVxMps = chassis.linearVelocityXMps();
        robotVyMps = chassis.linearVelocityYMps();
        robotVzMps = chassis.linearVelocityZMps();
        robotWxRps = chassis.angularVelocityXRps();
        robotWyRps = chassis.angularVelocityYRps();
        robotWzRps = chassis.angularVelocityZRps();
      }
      for (int r = 1; r < robotCount && r < bodies; r++) {
        RigidBodySnapshot snap = nativeBridge.readBodySnapshot(r);
        extraX[r] = snap.positionXMeters();
        extraY[r] = snap.positionYMeters();
        extraZ[r] = snap.positionZMeters();
        extraQw[r] = snap.quaternionW();
        extraQx[r] = snap.quaternionX();
        extraQy[r] = snap.quaternionY();
        extraQz[r] = snap.quaternionZ();
        extraVx[r] = snap.linearVelocityXMps();
        extraVy[r] = snap.linearVelocityYMps();
        extraWz[r] = snap.angularVelocityZRps();
      }
      double halfTrack = 0.5 * config.trackWidthMeters();
      if (holonomicMode) {
        double chassisSpeedMps = Math.hypot(robotVxMps, robotVyMps);
        double yawTangentialMps = Math.abs(robotWzRps) * halfTrack;
        double holonomicRotorOmega =
            ((chassisSpeedMps + yawTangentialMps) / wheelRadiusMeters) * driveGearRatio;
        for (int i = 0; i < 4; i++) {
          rotorVelocitiesRadPerSec[i] = holonomicRotorOmega;
        }
      } else {
        double vForwardBody = robotVxMps * cosYaw + robotVyMps * sinYaw;
        double vLeft = vForwardBody - robotWzRps * halfTrack;
        double vRight = vForwardBody + robotWzRps * halfTrack;
        double leftRotorOmega = (vLeft / wheelRadiusMeters) * driveGearRatio;
        double rightRotorOmega = (vRight / wheelRadiusMeters) * driveGearRatio;
        rotorVelocitiesRadPerSec[0] = leftRotorOmega;
        rotorVelocitiesRadPerSec[1] = rightRotorOmega;
        rotorVelocitiesRadPerSec[2] = leftRotorOmega;
        rotorVelocitiesRadPerSec[3] = rightRotorOmega;
      }
      for (int i = 0; i < 4; i++) {
        rotorPositionsRad[i] += rotorVelocitiesRadPerSec[i] * SUBSTEP_SECONDS;
      }
    } else {
      double dragForce = 18.0 * robotVxMps;
      robotVxMps += (fxBody - dragForce) / config.chassisMassKilograms() * SUBSTEP_SECONDS;
      robotXMeters += robotVxMps * SUBSTEP_SECONDS;
      double wheelOmega = robotVxMps / wheelRadiusMeters;
      double rotorOmega = wheelOmega * driveGearRatio;
      for (int i = 0; i < 4; i++) {
        rotorVelocitiesRadPerSec[i] = rotorOmega;
        rotorPositionsRad[i] += rotorOmega * SUBSTEP_SECONDS;
      }
      if (nativeBridge != null) {
        if (gamePieceCount == 0 || (arenaSubstepTick++ & 1) == 0) {
          nativeBridge.step(gamePieceCount > 0 ? ARENA_STEP_SECONDS : SUBSTEP_SECONDS);
        }
      }
    }

    // The arena steps MuJoCo every second substep. In between, the last acceleration still holds.
    if (physicsStepSeconds > 0.0) {
      chassisAccelXMpsSq = (robotVxMps - imuPreviousVxMps) / physicsStepSeconds;
      chassisAccelYMpsSq = (robotVyMps - imuPreviousVyMps) / physicsStepSeconds;
      chassisAccelZMpsSq = (robotVzMps - imuPreviousVzMps) / physicsStepSeconds;
      imuPreviousVxMps = robotVxMps;
      imuPreviousVyMps = robotVyMps;
      imuPreviousVzMps = robotVzMps;
    }
    lastImuSample =
        imuModel.sampleWorldMotion(
            robotQw,
            robotQx,
            robotQy,
            robotQz,
            chassisAccelXMpsSq,
            chassisAccelYMpsSq,
            chassisAccelZMpsSq,
            robotWxRps,
            robotWyRps,
            robotWzRps,
            SUBSTEP_SECONDS,
            true);

    for (int i = projectiles.size() - 1; i >= 0; i--) {
      ProjectileAerodynamicsModel.ProjectileFlightState next =
          aerodynamicsModel.stepRk4(projectiles.get(i), SUBSTEP_SECONDS);
      if (next.positionMeters().z() <= 0.0) {
        projectiles.remove(i);
      } else {
        projectiles.set(i, next);
      }
    }

    for (HardwareSimulationAdapter adapter : config.adapters()) {
      double cmd = adapter.readCommandedOutput(simTimeSeconds);
      if (Double.isFinite(cmd) && Math.abs(cmd) > 1.0e-9) {
        commandedDriveVolts[0] = cmd;
      }
    }
  }

  private void publishAdapters(final double simTimeSeconds) {
    for (HardwareSimulationAdapter adapter : config.adapters()) {
      adapter.publishPhysicsState(
          rotorPositionsRad[0], rotorVelocitiesRadPerSec[0], lastBusVoltageVolts, simTimeSeconds);
    }
  }

  private static SeasonFieldProvider resolveFieldProvider(final String fieldId) {
    return SeasonFieldRegistry.discover()
        .findByIdentifier(fieldId)
        .orElseThrow(() -> new IllegalArgumentException("Unknown season field: " + fieldId));
  }

  private static void validateRobotCount(final int count) {
    if (count < 1 || count > MAX_ARENA_ROBOTS) {
      throw new IllegalArgumentException("robotCount must be in [1, " + MAX_ARENA_ROBOTS + "]");
    }
  }

  private void validateRobotIndex(final int index) {
    if (index < 0 || index >= robotCount) {
      throw new IllegalArgumentException(
          "robotIndex out of bounds: " + index + " (robotCount=" + robotCount + ")");
    }
  }

  private static double[][] defaultSpawnPositions(final SeasonFieldManifest manifest) {
    double l = manifest.fieldLengthMeters();
    double hw = 0.5 * manifest.fieldWidthMeters();
    return new double[][] {
      {2.0, hw},
      {2.0, Math.max(1.0, hw - 1.8)},
      {2.0, Math.min(manifest.fieldWidthMeters() - 1.0, hw + 1.8)},
      {Math.max(4.0, l - 2.0), hw},
      {Math.max(4.0, l - 2.0), Math.max(1.0, hw - 1.8)},
      {Math.max(4.0, l - 2.0), Math.min(manifest.fieldWidthMeters() - 1.0, hw + 1.8)}
    };
  }

  private static String buildRobotArenaMjcf(
      final double chassisMassKg, final SeasonFieldManifest manifest, final int count) {
    double halfL = 0.5 * manifest.fieldLengthMeters();
    double halfW = 0.5 * manifest.fieldWidthMeters();
    double[][] spawns = defaultSpawnPositions(manifest);
    StringBuilder xml = new StringBuilder(1024);
    xml.append(
        String.format(
            Locale.ROOT,
            "<mujoco model=\"yaps_world\">"
                + "<option timestep=\"0.001\" gravity=\"0 0 -9.80665\"/>"
                + "<worldbody>"
                + "<geom name=\"carpet\" type=\"plane\" size=\"%.2f %.2f 0.1\""
                + " friction=\"%.2f 0.005 0.0001\"/>"
                + "<geom name=\"wall_blue\" type=\"box\" pos=\"-0.05 %.3f 0.50\" size=\"0.05 %.3f 0.50\"/>"
                + "<geom name=\"wall_red\" type=\"box\" pos=\"%.3f %.3f 0.50\" size=\"0.05 %.3f 0.50\"/>"
                + "<geom name=\"wall_south\" type=\"box\" pos=\"%.3f -0.05 0.50\" size=\"%.3f 0.05 0.50\"/>"
                + "<geom name=\"wall_north\" type=\"box\" pos=\"%.3f %.3f 0.50\" size=\"%.3f 0.05 0.50\"/>",
            manifest.fieldLengthMeters(),
            manifest.fieldWidthMeters(),
            manifest.carpetFrictionCoefficient(),
            halfW,
            halfW,
            manifest.fieldLengthMeters() + 0.05,
            halfW,
            halfW,
            halfL,
            halfL,
            halfL,
            manifest.fieldWidthMeters() + 0.05,
            halfL));
    for (int i = 0; i < count; i++) {
      String bodyName = i == 0 ? "robot_chassis" : ("robot_" + i);
      xml.append(
          String.format(
              Locale.ROOT,
              "<body name=\"%s\" pos=\"%.3f %.3f 0.25\">"
                  + "<freejoint/>"
                  + "<geom type=\"box\" size=\"0.35 0.35 0.15\" mass=\"%.2f\""
                  + " friction=\"0.02 0.001 0.0001\" priority=\"1\"/>"
                  + "</body>",
              bodyName,
              spawns[i][0],
              spawns[i][1],
              chassisMassKg));
    }
    xml.append("</worldbody></mujoco>");
    return xml.toString();
  }

  private static double requireFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(fieldName + " must be finite");
    }
    return value;
  }

  /**
   * Creates a multi-robot + game-piece arena.
   *
   * @param c config
   * @param lib native lib
   * @param r robot count
   * @param g game piece count
   * @param rad radius
   * @param mass mass
   * @param obs obstacles
   * @return world
   */
  public static YapsWorld createArena(
      final RobotSimulationConfig c,
      final Path lib,
      final int r,
      final int g,
      final double rad,
      final double mass,
      final List<ArenaObstacle> obs) {
    return createArena(c, lib, r, g, rad, mass, obs, null);
  }

  /**
   * Creates a compliant-field arena.
   *
   * @param c config
   * @param lib lib
   * @param r robots
   * @param g game pieces
   * @param rad radius
   * @param mass mass
   * @param obs obstacles
   * @param spec field spec
   * @return world
   */
  public static YapsWorld createArena(
      final RobotSimulationConfig c,
      final Path lib,
      final int r,
      final int g,
      final double rad,
      final double mass,
      final List<ArenaObstacle> obs,
      final @Nullable ArenaFieldSpec spec) {
    validateRobotCount(r);
    var prov = resolveFieldProvider(c.seasonFieldIdentifier());
    var nc =
        new SimulationWorldConfig(
            SimulationWorldConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED,
            g > 0 ? ARENA_STEP_SECONDS : SUBSTEP_SECONDS,
            c.deterministicSeed(),
            Math.max(64, r + g + 48),
            32);
    var br = NativePhysicsBridge.open(lib, nc);
    try {
      br.loadMjcf(
          buildArenaMjcf(c.chassisMassKilograms(), prov.manifest(), r, g, rad, mass, obs, spec));
      return new YapsWorld(c, prov, br, r, g, rad);
    } catch (RuntimeException ex) {
      br.close();
      throw ex;
    }
  }

  /**
   * Creates a headless arena.
   *
   * @param c config
   * @param r robot count
   * @param g game piece count
   * @param rad radius
   * @return world
   */
  public static YapsWorld createHeadlessArena(
      final RobotSimulationConfig c, final int r, final int g, final double rad) {
    validateRobotCount(r);
    return new YapsWorld(c, resolveFieldProvider(c.seasonFieldIdentifier()), null, r, g, rad);
  }

  /**
   * Returns game piece radius.
   *
   * @return radius
   */
  public double gamePieceRadiusMeters() {
    return gamePieceRadiusMeters;
  }

  /**
   * Returns game piece capacity.
   *
   * @return capacity
   */
  public int gamePieceCount() {
    return gamePieceCount;
  }

  /**
   * Returns whether game piece is active.
   *
   * @param i index
   * @return active
   */
  public boolean isGamePieceActive(final int i) {
    return i >= 0 && i < gamePieceCount && gpActive[i];
  }

  /**
   * Places a game piece in play.
   *
   * @param i index
   * @param x x
   * @param y y
   * @param z z
   * @param zv zero velocity
   */
  public void setGamePiecePose(
      final int i, final double x, final double y, final double z, final boolean zv) {
    if (i < 0 || i >= gamePieceCount) throw new IllegalArgumentException("gp: " + i);
    gpActive[i] = true;
    gpX[i] = x;
    gpY[i] = y;
    gpZ[i] = z;
    if (zv) {
      gpVx[i] = 0;
      gpVy[i] = 0;
      gpVz[i] = 0;
    }
    if (nativeBridge != null) nativeBridge.setBodyPose(robotCount + i, x, y, z, 1, 0, 0, 0, zv);
  }

  /**
   * Launches a game piece.
   *
   * @param i index
   * @param x x
   * @param y y
   * @param z z
   * @param vx vx
   * @param vy vy
   * @param vz vz
   */
  public void launchGamePiece(
      final int i,
      final double x,
      final double y,
      final double z,
      final double vx,
      final double vy,
      final double vz) {
    setGamePiecePose(i, x, y, z, false);
    gpVx[i] = vx;
    gpVy[i] = vy;
    gpVz[i] = vz;
    if (nativeBridge != null) nativeBridge.setBodyVelocity(robotCount + i, vx, vy, vz, 0, 0, 0);
  }

  /**
   * Parks a held game piece.
   *
   * @param i index
   */
  public void parkGamePiece(final int i) {
    if (i < 0 || i >= gamePieceCount) return;
    gpActive[i] = false;
    double px = -42.0 - 0.45 * (i % 20), py = -42.0 - 0.45 * Math.floorDiv(i, 20), pz = 50.05;
    gpX[i] = px;
    gpY[i] = py;
    gpZ[i] = pz;
    gpVx[i] = 0;
    gpVy[i] = 0;
    gpVz[i] = 0;
    if (nativeBridge != null)
      nativeBridge.setBodyPose(robotCount + i, px, py, pz, 1, 0, 0, 0, true);
  }

  /**
   * Returns Blue-origin pose.
   *
   * @param i index
   * @return pose
   */
  public AdvantageScopePoseBridge.TelemetryPose gamePiecePoseBlueOrigin(final int i) {
    return new AdvantageScopePoseBridge.TelemetryPose(gpX[i], gpY[i], gpZ[i], 1, 0, 0, 0);
  }

  /**
   * Returns active Blue-origin poses.
   *
   * @return poses
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> activeGamePiecePosesBlueOrigin() {
    var o = new ArrayList<AdvantageScopePoseBridge.TelemetryPose>();
    for (int i = 0; i < gamePieceCount; i++) if (gpActive[i]) o.add(gamePiecePoseBlueOrigin(i));
    return o;
  }

  /**
   * Returns active Center-origin poses.
   *
   * @return poses
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> activeGamePiecePosesCenterOrigin() {
    return activeGamePiecePosesBlueOrigin().stream().map(poseBridge::toCenterOrigin).toList();
  }

  /**
   * Returns all robot Blue-origin poses.
   *
   * @return poses
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> allRobotPosesBlueOrigin() {
    var o = new ArrayList<AdvantageScopePoseBridge.TelemetryPose>(robotCount);
    for (int i = 0; i < robotCount; i++) o.add(robotPoseBlueOrigin(i));
    return o;
  }

  /**
   * Returns all robot Center-origin poses.
   *
   * @return poses
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> allRobotPosesCenterOrigin() {
    return allRobotPosesBlueOrigin().stream().map(poseBridge::toCenterOrigin).toList();
  }

  private static String buildArenaMjcf(
      final double massKg,
      final SeasonFieldManifest m,
      final int rCount,
      final int gpCount,
      final double gpR,
      final double gpMass,
      final List<ArenaObstacle> obs,
      final @Nullable ArenaFieldSpec spec) {
    String base = buildRobotArenaMjcf(spec != null ? 0.80 * massKg : massKg, m, rCount);
    var sb = new StringBuilder(base.length() + gpCount * 140);
    if (spec != null) {
      base =
          base.replace(
              "timestep=\"0.001\" gravity=\"0 0 -9.80665\"/>",
              "timestep=\"0.002\" gravity=\"0 0 -9.80665\" density=\"1.225\""
                  + " viscosity=\"1.8e-5\" solver=\"Newton\" jacobian=\"sparse\""
                  + " iterations=\"24\"/>");
      base =
          base.replace(
              " 0.005 0.0001\"/>",
              " 0.025 0.025\" priority=\"1\" condim=\"6\" solref=\"0.018 0.88\"/>");
      String wGeom =
          String.format(
              Locale.ROOT,
              "size=\"0.0508\" mass=\"%.2f\" friction=\"0.02 0.001 0.0001\""
                  + " priority=\"2\" solref=\"0.024 1.0\"/>",
              0.05 * massKg);
      base =
          base.replace(
                  "friction=\"0.02 0.001 0.0001\" priority=\"1\"/>",
                  "friction=\"0.02 0.001 0.0001\" priority=\"2\" solref=\"0.024 1.0\"/>")
              .replace(
                  "<geom type=\"box\" size=\"0.35 0.35 0.15\"",
                  "<geom type=\"sphere\" pos=\"0.32 0.32 -0.0992\" "
                      + wGeom
                      + "<geom type=\"sphere\" pos=\"0.32 -0.32 -0.0992\" "
                      + wGeom
                      + "<geom type=\"sphere\" pos=\"-0.32 0.32 -0.0992\" "
                      + wGeom
                      + "<geom type=\"sphere\" pos=\"-0.32 -0.32 -0.0992\" "
                      + wGeom
                      + "<geom type=\"box\" pos=\"0 0 0.03\" size=\"0.42 0.42 0.10\"");
      if (spec.perimeter() != null) {
        base = base.replaceAll("<geom name=\"wall_(blue|red|south|north)\"[^/]*/>", "");
      }
    }
    sb.append(base, 0, base.length() - "</worldbody></mujoco>".length());
    sb.append(
        "<geom name=\"parking_floor\" type=\"box\" pos=\"-50 -50 49.85\" size=\"18 18 0.05\""
            + " priority=\"2\" condim=\"1\" friction=\"0 0 0\" solref=\"0.02 1.0\"/>");
    if (obs != null)
      for (int k = 0; k < obs.size(); k++) {
        var o = obs.get(k);
        sb.append(
            String.format(
                Locale.ROOT,
                "<geom name=\"obs_%d\" type=\"box\" pos=\"%.3f %.3f %.3f\" size=\"%.3f %.3f %.3f\"/>",
                k,
                0.5 * (o.minX() + o.maxX()),
                0.5 * (o.minY() + o.maxY()),
                0.5 * o.heightMeters(),
                0.5 * (o.maxX() - o.minX()),
                0.5 * (o.maxY() - o.minY()),
                0.5 * o.heightMeters()));
      }
    for (int i = 0; i < gpCount; i++)
      sb.append(
          String.format(
              Locale.ROOT,
              "<body name=\"fuel_%d\" pos=\"%.3f %.3f 50.05\"><freejoint/>"
                  + "<geom type=\"sphere\" size=\"%.4f\" mass=\"%.4f\""
                  + " condim=\"3\" friction=\"0.55 0.005 0.0001\" solref=\"0.018 0.88\""
                  + " solimp=\"0.9 0.95 0.001\"/></body>",
              i,
              -42.0 - 0.45 * (i % 20),
              -42.0 - 0.45 * Math.floorDiv(i, 20),
              gpR,
              gpMass));
    if (spec != null)
      ArenaFieldSpec.appendMjcfElements(sb, spec, m.fieldLengthMeters(), m.fieldWidthMeters());
    return sb.append("</worldbody></mujoco>").toString();
  }

  /**
   * Parks active balls that dropped through a Hub funnel throat or escaped field bounds.
   *
   * @param funnels hub funnels
   * @param outAlliances receives alliance per captured ball
   * @return total parked count
   */
  public int pollFunnelCaptures(
      final List<ArenaFieldSpec.HubFunnel> funnels, final List<String> outAlliances) {
    int count = 0;
    double fl = fieldProvider.manifest().fieldLengthMeters(),
        fw = fieldProvider.manifest().fieldWidthMeters();
    for (int i = 0; i < gamePieceCount; i++) {
      if (!gpActive[i]) continue;
      double x = gpX[i], y = gpY[i], z = gpZ[i];
      boolean hit = false;
      if (funnels != null)
        for (var f : funnels) {
          if (z >= 0.45
              && z <= f.throatHeightM() + 0.12
              && Math.hypot(x - f.xCenter(), y - f.yCenter()) <= f.throatRadiusM() + 0.10) {
            parkGamePiece(i);
            outAlliances.add(f.alliance());
            count++;
            hit = true;
            break;
          }
        }
      if (!hit && (x < -0.25 || x > fl + 0.25 || y < -0.25 || y > fw + 0.25)) {
        parkGamePiece(i);
        count++;
      }
    }
    return count;
  }

  /**
   * Returns live Blue-origin poses of all flexing perimeter walls, Hub funnel panels, and nets.
   *
   * @return flexing panel poses
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> flexingFieldPanelPosesBlueOrigin() {
    return List.copyOf(flexPanels);
  }

  /**
   * Returns current peak perimeter wall elastic deflection in meters.
   *
   * @return peak perimeter flex in meters
   */
  public double maxPerimeterFlexMeters() {
    return maxPerimFlexM;
  }

  /**
   * Returns current peak Hub funnel/net hinge deflection in degrees.
   *
   * @return peak funnel flex in degrees
   */
  public double maxFunnelFlexDegrees() {
    return maxFunnelFlexDeg;
  }
}
