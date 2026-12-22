// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.DoubleConsumer;
import java.util.stream.IntStream;
import org.jspecify.annotations.Nullable;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.bus.DeterministicCanBus;
import yaps.core.bus.SubstepSimulationScheduler;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.electrical.LeadAcidBatteryModel;
import yaps.core.field.SeasonFieldRegistry;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RobotPlacement;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.scene.RobotModel;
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

  /** Height of the built-in chassis body's origin above the carpet in meters. */
  public static final double BUILT_IN_ORIGIN_HEIGHT_METERS = ArenaMjcf.RESTING_HEIGHT_METERS;

  private static final String ROBOT_MODEL_PREFIX = "robot_0/";
  private static final double AMBIENT_TEMP_CELSIUS = 22.0;
  private static final double SUBSTEP_SECONDS = 0.001;
  private static final double ARENA_STEP_SECONDS = 0.002;
  private static final int MAX_ARENA_ROBOTS = 6;
  private static final int DRIVE_MODULES = 4;

  /** Constant draw of controllers, radio and sensors. */
  private static final double ELECTRONICS_CURRENT_AMPS = 6.0;

  private static final double NOMINAL_BUS_VOLTS = 12.0;
  private static final double DEFAULT_GAME_PIECE_RADIUS_METERS =
      ProjectileAerodynamicsPreset.FUEL_SPHERE.radiusMeters();

  private final RobotSimulationConfig config;
  private final SeasonFieldProvider fieldProvider;
  private final @Nullable NativePhysicsBridge nativeBridge;
  private final SubstepSimulationScheduler scheduler;
  private final DeterministicCanBus canBus;
  private final LeadAcidBatteryModel battery;
  private final BodyFrameImuModel imuModel;
  private final ProjectileAerodynamicsModel aerodynamicsModel;
  private final AdvantageScopePoseBridge poseBridge;
  private final List<ProjectileAerodynamicsModel.ProjectileFlightState> projectiles =
      new ArrayList<>();

  // Chassis motion at the last physics step, differentiated for the IMU accelerometer.
  private double imuPreviousVxMps;
  private double imuPreviousVyMps;
  private double imuPreviousVzMps;
  private double chassisAccelXMpsSq;
  private double chassisAccelYMpsSq;
  private double chassisAccelZMpsSq;
  private double lastBusVoltageVolts;
  private double lastTotalCurrentAmps;
  private double lastPeakMotorTempCelsius = AMBIENT_TEMP_CELSIUS;
  private BodyFrameImuModel.ImuSample lastImuSample;
  private final int robotCount;

  /** Pose and velocity per robot. Robot 0 is the one with motors, battery and IMU. */
  private final ChassisState[] robots;

  private final SwerveDriveModel[] drives;
  private final double headlessYawInertia;

  /** Adapters for drive modules FL, FR, BL, BR in registration order, then plain observers. */
  private final HardwareSimulationAdapter[] adapters;

  /** Whether an adapter has ever sent a command, so that its later zeros count as commands. */
  private final boolean[] adapterCommands;

  private final double[] bodyState = new double[NativePhysicsBridge.BODY_STATE_VALUES];
  private final DoubleConsumer physicsSubstep = this::stepInnerSubstep;
  private final DoubleConsumer odometryPublish = this::publishAdapters;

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

  // Indices of the native dynamic bodies, looked up by name once at load.
  private final int[] robotBody;
  private final int[] gamePieceBody;
  private final int[] flexPanelBody;
  private final Map<String, Integer> jointIndexByName = new HashMap<>();
  private final Map<String, Integer> actuatorIndexByName = new HashMap<>();
  private final double[] motorCommands;
  private final boolean[] motorCommandChanged;
  private final double originHeightMeters;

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
    this(
        config,
        fieldProvider,
        nativeBridge,
        robotCount,
        0,
        DEFAULT_GAME_PIECE_RADIUS_METERS,
        List.of(),
        null);
  }

  private YapsWorld(
      final RobotSimulationConfig config,
      final SeasonFieldProvider fieldProvider,
      final @Nullable NativePhysicsBridge nativeBridge,
      final int robotCount,
      final int gamePieceCount,
      final double gamePieceRadiusMeters,
      final List<ArenaFieldSpec.BumpRamp> ramps,
      final @Nullable RobotModel robotModel) {
    List<String> bodies = nativeBridge != null ? nativeBridge.bodyNames() : List.of();
    Map<String, Integer> bodyIndexByName = new HashMap<>();
    for (int i = 0; i < bodies.size(); i++) {
      bodyIndexByName.put(bodies.get(i), i);
    }
    this.robotBody = new int[robotCount];
    for (int i = 0; i < robotCount; i++) {
      this.robotBody[i] =
          indexOrDefault(
              bodyIndexByName,
              robotModel != null
                  ? ROBOT_MODEL_PREFIX + robotModel.rootBodyName()
                  : ArenaMjcf.robotBodyName(i),
              i);
    }
    this.gamePieceBody = new int[gamePieceCount];
    for (int i = 0; i < gamePieceCount; i++) {
      this.gamePieceBody[i] = indexOrDefault(bodyIndexByName, "fuel_" + i, robotCount + i);
    }
    this.flexPanelBody = findFlexPanelBodies(bodies, robotBody, gamePieceBody);
    if (nativeBridge != null && robotModel != null) {
      indexRobotNames(nativeBridge.jointNames(), jointIndexByName);
      indexRobotNames(nativeBridge.actuatorNames(), actuatorIndexByName);
    }
    int actuators = nativeBridge != null ? nativeBridge.actuatorNames().size() : 0;
    this.motorCommands = new double[actuators];
    this.motorCommandChanged = new boolean[actuators];
    this.originHeightMeters =
        robotModel != null ? robotModel.originHeightMeters() : BUILT_IN_ORIGIN_HEIGHT_METERS;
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
    this.fieldProvider = fieldProvider;
    this.nativeBridge = nativeBridge;
    this.scheduler = new SubstepSimulationScheduler();
    this.canBus =
        new DeterministicCanBus(config.vendorProfile().defaultCanBus(), config.deterministicSeed());
    this.battery = new LeadAcidBatteryModel(config.batteryPack(), AMBIENT_TEMP_CELSIUS);
    this.imuModel = new BodyFrameImuModel(config.imuPreset(), config.deterministicSeed());
    this.aerodynamicsModel =
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FUEL_SPHERE);
    SeasonFieldManifest manifest = fieldProvider.manifest();
    this.poseBridge =
        new AdvantageScopePoseBridge(manifest.fieldLengthMeters(), manifest.fieldWidthMeters());
    this.headlessYawInertia = ArenaMjcf.robotInertia(config.chassisMassKilograms(), false)[1];
    this.robots = new ChassisState[robotCount];
    this.drives = new SwerveDriveModel[robotCount];
    DriveChassis chassis =
        nativeBridge != null && robotModel != null
            ? DriveChassis.of(config, nativeBridge.massProperties(robotBody[0]), originHeightMeters)
            : DriveChassis.builtIn(config);
    double[][] spawns = ArenaMjcf.spawnPositions(manifest);
    for (int i = 0; i < robotCount; i++) {
      this.robots[i] = new ChassisState();
      this.robots[i].setLevelPose(spawns[i][0], spawns[i][1], originHeightMeters, 0.0);
      this.drives[i] = new SwerveDriveModel(config, chassis, ramps, i == 0, AMBIENT_TEMP_CELSIUS);
    }
    this.adapters = config.adapters().toArray(HardwareSimulationAdapter[]::new);
    this.adapterCommands = new boolean[adapters.length];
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
    setRobotHolonomicDriveTarget(0, vxWorldMps, vyWorldMps, omegaRadPerSec);
  }

  /**
   * Synchronizes the 2D robot chassis pose across JVM state and native MuJoCo.
   *
   * @param xMeters world-frame X position in meters
   * @param yMeters world-frame Y position in meters
   * @param yawRad world-frame yaw angle in radians (CCW positive)
   */
  public void setRobotPose(final double xMeters, final double yMeters, final double yawRad) {
    setRobotPose(xMeters, yMeters, robots[0].z, yawRad, false);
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
    setRobotPose(0, xMeters, yMeters, zMeters, yawRad, zeroVelocity);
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
   * Creates a live YAPS simulation world with a custom robot in place of the built-in chassis.
   *
   * <p>The robot starts with its wheels on the carpet. Drive forces act on its root body, and its
   * mechanisms ride along. Mass and center of mass come from the robot's MJCF, so {@link
   * RobotSimulationConfig#chassisMassKilograms()} and {@link
   * RobotSimulationConfig#centerOfMassHeightMeters()} are not used. The wheels stand at the corners
   * of a square as wide as {@link RobotSimulationConfig#trackWidthMeters()}.
   *
   * <p>The grip of each wheel assumes that the center of mass stays where it is at the start: as
   * high as the mechanisms put it then, and centered between the wheels. Tipping uses the real one.
   *
   * @param config validated robot simulation configuration
   * @param nativeLibraryPath absolute path to {@code libyaps_native.so} / {@code .dll} / {@code
   *     .dylib}
   * @param robot robot to simulate
   * @return initialized live {@link YapsWorld} instance
   * @throws IllegalStateException if the robot cannot be loaded, or if the native library was built
   *     without MuJoCo
   */
  public static YapsWorld create(
      final RobotSimulationConfig config, final Path nativeLibraryPath, final RobotModel robot) {
    Objects.requireNonNull(config, "config must not be null");
    Objects.requireNonNull(nativeLibraryPath, "nativeLibraryPath must not be null");
    Objects.requireNonNull(robot, "robot must not be null");
    SeasonFieldProvider provider = resolveFieldProvider(config.seasonFieldIdentifier());
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(nativeLibraryPath, robotWorldConfig(config));
    try {
      if (!bridge.isMujocoEnabled()) {
        throw new IllegalStateException("A custom robot needs a native library with MuJoCo");
      }
      double[] spawn = ArenaMjcf.spawnPositions(provider.manifest())[0];
      bridge.loadMjcfWithRobot(
          robotArenaMjcf(config, provider.manifest(), 0),
          robot,
          new RobotPlacement(
              ROBOT_MODEL_PREFIX,
              spawn[0],
              spawn[1],
              robot.originHeightMeters(),
              0.5 * config.trackWidthMeters(),
              config.wheelRadiusMeters()));
      return new YapsWorld(
          config, provider, bridge, 1, 0, DEFAULT_GAME_PIECE_RADIUS_METERS, List.of(), robot);
    } catch (RuntimeException ex) {
      bridge.close();
      throw ex;
    }
  }

  /** Builds a field with walls and robots, but no game pieces. */
  private static String robotArenaMjcf(
      final RobotSimulationConfig config, final SeasonFieldManifest manifest, final int robots) {
    return new ArenaMjcf(
            manifest,
            SUBSTEP_SECONDS,
            config.chassisMassKilograms(),
            config.centerOfMassHeightMeters(),
            robots,
            0,
            DEFAULT_GAME_PIECE_RADIUS_METERS,
            ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms(),
            List.of(),
            null,
            config.gamePieceVariation(),
            config.deterministicSeed())
        .build();
  }

  private static SimulationWorldConfig robotWorldConfig(final RobotSimulationConfig config) {
    return new SimulationWorldConfig(
        SimulationWorldConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED,
        SUBSTEP_SECONDS,
        config.deterministicSeed(),
        64,
        32);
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
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(nativeLibraryPath, robotWorldConfig(config));
    try {
      bridge.loadMjcf(robotArenaMjcf(config, provider.manifest(), robotCount));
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
   * Returns the actuator names of the custom robot, as written in its MJCF.
   *
   * @return immutable set of names, empty for the built-in chassis
   */
  public Set<String> motorNames() {
    return Set.copyOf(actuatorIndexByName.keySet());
  }

  /**
   * Returns the slide and hinge joint names of the custom robot, as written in its MJCF.
   *
   * @return immutable set of names, empty for the built-in chassis
   */
  public Set<String> jointNames() {
    return Set.copyOf(jointIndexByName.keySet());
  }

  /**
   * Commands one actuator of the custom robot. The value takes effect at the next physics step and
   * holds until it is changed.
   *
   * <p>The value goes to MuJoCo unchanged, so the actuator in the MJCF decides what it means: a
   * {@code <position>} actuator takes a target position, a {@code <motor>} a force or torque.
   * Commands start at zero. These actuators do not draw battery current.
   *
   * @param actuatorName actuator name in the robot's MJCF
   * @param value finite command
   * @throws IllegalArgumentException if the robot has no such actuator or the value is not finite
   */
  public void setMotorCommand(final String actuatorName, final double value) {
    int index = requireIndex(actuatorIndexByName, actuatorName, "actuator");
    motorCommands[index] = requireFinite(value, "value");
    motorCommandChanged[index] = true;
  }

  /**
   * Returns the position of a slide or hinge joint of the custom robot.
   *
   * @param jointName joint name in the robot's MJCF
   * @return position in meters or radians
   * @throws IllegalArgumentException if the robot has no such joint
   */
  public double jointPosition(final String jointName) {
    int index = requireIndex(jointIndexByName, jointName, "slide or hinge joint");
    return Objects.requireNonNull(nativeBridge).jointPosition(index);
  }

  /**
   * Returns the velocity of a slide or hinge joint of the custom robot.
   *
   * @param jointName joint name in the robot's MJCF
   * @return velocity in m/s or rad/s
   * @throws IllegalArgumentException if the robot has no such joint
   */
  public double jointVelocity(final String jointName) {
    int index = requireIndex(jointIndexByName, jointName, "slide or hinge joint");
    return Objects.requireNonNull(nativeBridge).jointVelocity(index);
  }

  /**
   * Returns the height of the reported robot poses above the carpet when the wheels touch it.
   *
   * @return origin height in meters
   */
  public double robotOriginHeightMeters() {
    return originHeightMeters;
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
    drives[robotIndex].setVelocityTarget(
        requireFinite(vxWorldMps, "vxWorldMps"),
        requireFinite(vyWorldMps, "vyWorldMps"),
        requireFinite(omegaRadPerSec, "omegaRadPerSec"));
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
    ChassisState robot = robots[robotIndex];
    robot.setLevelPose(
        requireFinite(xMeters, "xMeters"),
        requireFinite(yMeters, "yMeters"),
        requireFinite(zMeters, "zMeters"),
        requireFinite(yawRad, "yawRad"));
    if (zeroVelocity) {
      robot.stop();
      drives[robotIndex].clearMotion();
      if (robotIndex == 0) {
        // A teleport is not an acceleration, so the IMU must not see the velocity jump.
        imuPreviousVxMps = 0.0;
        imuPreviousVyMps = 0.0;
        imuPreviousVzMps = 0.0;
        chassisAccelXMpsSq = 0.0;
        chassisAccelYMpsSq = 0.0;
        chassisAccelZMpsSq = 0.0;
      }
    }
    if (nativeBridge != null && nativeBridge.isMujocoEnabled()) {
      nativeBridge.setBodyPose(
          robotBody[robotIndex],
          robot.x,
          robot.y,
          robot.z,
          robot.qw,
          robot.qx,
          robot.qy,
          robot.qz,
          zeroVelocity);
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
    return robots[robotIndex].pose();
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
    SwerveDriveModel drive = drives[0];
    drive.useOpenLoopVoltage();
    drive.setVoltage(0, requireFinite(frontLeftVolts, "frontLeftVolts"));
    drive.setVoltage(1, requireFinite(frontRightVolts, "frontRightVolts"));
    drive.setVoltage(2, requireFinite(backLeftVolts, "backLeftVolts"));
    drive.setVoltage(3, requireFinite(backRightVolts, "backRightVolts"));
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
        physicsSubstep,
        odometryPublish,
        simTime -> {
          // 50 Hz robot periodic boundary hook.
        });

    if (nativeBridge != null && nativeBridge.bodyCount() > 0) {
      for (int i = 0; i < gamePieceCount; i++) {
        nativeBridge.copyBodyState(gamePieceBody[i], bodyState);
        gpX[i] = bodyState[0];
        gpY[i] = bodyState[1];
        gpZ[i] = bodyState[2];
      }
      flexPanels.clear();
      int fN = flexPanelBody.length;
      if (flexRestX.length != fN) {
        flexRestX = new double[fN];
        flexRestY = new double[fN];
        flexRestQw = new double[fN];
        flexRestQx = new double[fN];
        flexRestQy = new double[fN];
        flexRestQz = new double[fN];
        for (int k = 0; k < fN; k++) {
          var b = nativeBridge.readBodySnapshot(flexPanelBody[k]);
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
        var b = nativeBridge.readBodySnapshot(flexPanelBody[k]);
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

    AdvantageScopePoseBridge.TelemetryPose bluePose = robots[0].pose();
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
        mujocoActive,
        originHeightMeters);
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

  /** Advances motors, battery, wheel forces, MuJoCo and the IMU by one 1 kHz substep. */
  void stepInnerSubstep(final double simTimeSeconds) {
    ChassisState chassis = robots[0];
    SwerveDriveModel drive = drives[0];
    boolean live = nativeBridge != null && nativeBridge.isMujocoEnabled();

    // Drive output fades to zero over the last volt above the brownout cutoff.
    double brownoutScale =
        Math.clamp(lastBusVoltageVolts - config.brownoutVoltageVolts(), 0.0, 1.0);
    drive.step(chassis, lastBusVoltageVolts, brownoutScale, !live, SUBSTEP_SECONDS);
    // Braking returns energy, so the drive share of the bus current can be negative.
    lastTotalCurrentAmps = ELECTRONICS_CURRENT_AMPS + drive.supplyCurrentAmps();
    lastPeakMotorTempCelsius = drive.peakWindingCelsius();
    lastBusVoltageVolts = battery.step(lastTotalCurrentAmps, SUBSTEP_SECONDS);

    double physicsStepSeconds = SUBSTEP_SECONDS;
    if (gamePieceCount > 0 && nativeBridge != null) {
      physicsStepSeconds = (arenaSubstepTick++ & 1) == 0 ? ARENA_STEP_SECONDS : 0.0;
    }
    if (nativeBridge != null && physicsStepSeconds > 0.0) {
      if (live) {
        applyWrench(0);
        for (int r = 1; r < robotCount; r++) {
          drives[r].step(robots[r], NOMINAL_BUS_VOLTS, 1.0, false, physicsStepSeconds);
          applyWrench(r);
        }
      }
      queueChangedMotorCommands(nativeBridge);
      nativeBridge.step(physicsStepSeconds);
      boolean hasBodies = nativeBridge.bodyCount() > 0;
      for (int r = 0; r < robotCount && hasBodies; r++) {
        nativeBridge.copyBodyState(robotBody[r], bodyState);
        robots[r].load(bodyState);
      }
    }
    if (!live) {
      physicsStepSeconds = SUBSTEP_SECONDS;
      moveOnFlatCarpet(chassis, drive);
    }

    // The arena steps MuJoCo every second substep. In between, the last acceleration still holds.
    if (physicsStepSeconds > 0.0) {
      chassisAccelXMpsSq = (chassis.vx - imuPreviousVxMps) / physicsStepSeconds;
      chassisAccelYMpsSq = (chassis.vy - imuPreviousVyMps) / physicsStepSeconds;
      chassisAccelZMpsSq = (chassis.vz - imuPreviousVzMps) / physicsStepSeconds;
      imuPreviousVxMps = chassis.vx;
      imuPreviousVyMps = chassis.vy;
      imuPreviousVzMps = chassis.vz;
    }
    lastImuSample =
        imuModel.sampleWorldMotion(
            chassis.qw,
            chassis.qx,
            chassis.qy,
            chassis.qz,
            chassisAccelXMpsSq,
            chassisAccelYMpsSq,
            chassisAccelZMpsSq,
            chassis.wx,
            chassis.wy,
            chassis.wz,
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

    for (int i = 0; i < adapters.length; i++) {
      double command = adapters[i].readCommandedOutput(simTimeSeconds);
      if (i >= DRIVE_MODULES || !Double.isFinite(command)) {
        continue;
      }
      // An adapter that only observes returns 0 forever and must not override other commands.
      adapterCommands[i] |= Math.abs(command) > 1.0e-9;
      if (adapterCommands[i]) {
        drive.setVoltage(i, command);
      }
    }
  }

  private void applyWrench(final int robotIndex) {
    SwerveDriveModel drive = drives[robotIndex];
    Objects.requireNonNull(nativeBridge)
        .setBodyWrench(
            robotBody[robotIndex],
            drive.forceX(),
            drive.forceY(),
            0.0,
            drive.torqueX(),
            drive.torqueY(),
            drive.torqueZ());
  }

  /** Moves a robot without MuJoCo. It stays level and has nothing to collide with. */
  private void moveOnFlatCarpet(final ChassisState chassis, final SwerveDriveModel drive) {
    double mass = config.chassisMassKilograms();
    chassis.vx += drive.forceX() / mass * SUBSTEP_SECONDS;
    chassis.vy += drive.forceY() / mass * SUBSTEP_SECONDS;
    chassis.wz += drive.torqueZ() / headlessYawInertia * SUBSTEP_SECONDS;
    double yaw = 2.0 * Math.atan2(chassis.qz, chassis.qw);
    chassis.setLevelPose(
        chassis.x + chassis.vx * SUBSTEP_SECONDS,
        chassis.y + chassis.vy * SUBSTEP_SECONDS,
        chassis.z,
        yaw + chassis.wz * SUBSTEP_SECONDS);
  }

  private void publishAdapters(final double simTimeSeconds) {
    for (int i = 0; i < adapters.length; i++) {
      int module = i < DRIVE_MODULES ? i : 0;
      adapters[i].publishPhysicsState(
          drives[0].rotorPosition(module),
          drives[0].rotorVelocity(module),
          lastBusVoltageVolts,
          simTimeSeconds);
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

  /**
   * Returns how often MuJoCo dropped contacts or constraints because a buffer was full.
   *
   * @return warning count since the world was created
   */
  int bufferFullWarnings() {
    return nativeBridge == null
        ? 0
        : nativeBridge.contactBufferFullWarnings() + nativeBridge.constraintBufferFullWarnings();
  }

  /** Without MuJoCo there are no bodies, and the native stub accepts any index. */
  private static int indexOrDefault(
      final Map<String, Integer> indexByName, final String name, final int fallback) {
    return Objects.requireNonNullElse(indexByName.get(name), fallback);
  }

  /** The panels are all bodies that belong neither to a robot nor to a game piece. */
  private static int[] findFlexPanelBodies(
      final List<String> bodies, final int[] robots, final int[] gamePieces) {
    boolean[] other = new boolean[bodies.size()];
    for (int[] group : List.of(robots, gamePieces)) {
      for (int index : group) {
        if (index < other.length) {
          other[index] = true;
        }
      }
    }
    return IntStream.range(0, bodies.size())
        .filter(i -> !other[i] && !bodies.get(i).startsWith(ROBOT_MODEL_PREFIX))
        .toArray();
  }

  private static void indexRobotNames(
      final List<String> names, final Map<String, Integer> indexByName) {
    for (int i = 0; i < names.size(); i++) {
      String name = names.get(i);
      if (name.startsWith(ROBOT_MODEL_PREFIX)) {
        indexByName.put(name.substring(ROBOT_MODEL_PREFIX.length()), i);
      }
    }
  }

  private static int requireIndex(
      final Map<String, Integer> indexByName, final String name, final String kind) {
    Integer index = indexByName.get(Objects.requireNonNull(name, "name must not be null"));
    if (index == null) {
      throw new IllegalArgumentException(
          "The robot has no "
              + kind
              + " named '"
              + name
              + "'. It has: "
              + new TreeSet<>(indexByName.keySet()));
    }
    return index;
  }

  private void queueChangedMotorCommands(final NativePhysicsBridge bridge) {
    for (int i = 0; i < motorCommands.length; i++) {
      if (motorCommandChanged[i]) {
        motorCommandChanged[i] = false;
        bridge.queueActuatorCommand(i, 0, motorCommands[i], lastBusVoltageVolts);
      }
    }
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
    double stepSeconds = g > 0 ? ARENA_STEP_SECONDS : SUBSTEP_SECONDS;
    var nc =
        new SimulationWorldConfig(
            SimulationWorldConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED,
            stepSeconds,
            c.deterministicSeed(),
            Math.max(64, r + g + 48),
            32);
    var br = NativePhysicsBridge.open(lib, nc);
    try {
      br.loadMjcf(
          new ArenaMjcf(
                  prov.manifest(),
                  stepSeconds,
                  c.chassisMassKilograms(),
                  c.centerOfMassHeightMeters(),
                  r,
                  g,
                  rad,
                  mass,
                  obs == null ? List.of() : obs,
                  spec,
                  c.gamePieceVariation(),
                  c.deterministicSeed())
              .build());
      return new YapsWorld(c, prov, br, r, g, rad, spec == null ? List.of() : spec.ramps(), null);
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
    return new YapsWorld(
        c, resolveFieldProvider(c.seasonFieldIdentifier()), null, r, g, rad, List.of(), null);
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
    if (nativeBridge != null) nativeBridge.setBodyPose(gamePieceBody[i], x, y, z, 1, 0, 0, 0, zv);
  }

  /**
   * Launches a game piece without spin.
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
    launchGamePiece(i, x, y, z, vx, vy, vz, 0.0, 0.0, 0.0);
  }

  /**
   * Launches a spinning game piece. Spin bends the flight through Magnus lift.
   *
   * <p>All axes are Blue-origin world axes. For a shot along +X, backspin is a negative {@code wy}.
   *
   * @param i index
   * @param x start X in meters
   * @param y start Y in meters
   * @param z start Z in meters
   * @param vx X velocity in m/s
   * @param vy Y velocity in m/s
   * @param vz Z velocity in m/s
   * @param wx angular velocity about X in rad/s
   * @param wy angular velocity about Y in rad/s
   * @param wz angular velocity about Z in rad/s
   */
  public void launchGamePiece(
      final int i,
      final double x,
      final double y,
      final double z,
      final double vx,
      final double vy,
      final double vz,
      final double wx,
      final double wy,
      final double wz) {
    setGamePiecePose(i, x, y, z, false);
    gpVx[i] = vx;
    gpVy[i] = vy;
    gpVz[i] = vz;
    if (nativeBridge != null)
      nativeBridge.setBodyVelocity(gamePieceBody[i], vx, vy, vz, wx, wy, wz);
  }

  /**
   * Parks a held game piece.
   *
   * @param i index
   */
  public void parkGamePiece(final int i) {
    if (i < 0 || i >= gamePieceCount) return;
    gpActive[i] = false;
    double[] parked = ArenaMjcf.parkingPosition(i);
    double px = parked[0], py = parked[1], pz = parked[2];
    gpX[i] = px;
    gpY[i] = py;
    gpZ[i] = pz;
    gpVx[i] = 0;
    gpVy[i] = 0;
    gpVz[i] = 0;
    if (nativeBridge != null)
      nativeBridge.setBodyPose(gamePieceBody[i], px, py, pz, 1, 0, 0, 0, true);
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
