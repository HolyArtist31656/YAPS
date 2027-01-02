// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.DoubleConsumer;
import java.util.stream.IntStream;
import org.jspecify.annotations.Nullable;
import yaps.core.aerodynamics.AerodynamicsMode;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.bus.DeterministicCanBus;
import yaps.core.bus.SubstepSimulationScheduler;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.TankDriveLayout;
import yaps.core.electrical.LeadAcidBatteryModel;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.field.SeasonFieldRegistry;
import yaps.core.nativebridge.ActuatorProperties;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.nativebridge.RobotPlacement;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.scene.RobotModel;
import yaps.core.sensors.AdvantageScopePoseBridge;
import yaps.core.sensors.BodyFrameImuModel;
import yaps.spi.HardwareSimulationAdapter;
import yaps.spi.MechanismActuator;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldProvider;

/**
 * Unified YAPS simulation runtime wiring MuJoCo 4.1.0 FFM, multi-rate scheduling, 4-module swerve
 * electro-thermal motors, 2-RC battery sag, 3D projectiles, sensors, and vendor adapters behind a
 * single {@link #stepRobotPeriod()} call.
 *
 * @deprecated Use {@link SimWorld}, which finds the native library itself and takes WPILib units.
 *     Both run the same physics. This class always uses the blue origin, and {@code SimWorld} uses
 *     {@link SimWorldConfig#withFieldOrigin}, which is another one by default.
 */
@Deprecated
public final class YapsWorld implements AutoCloseable {

  /** Height of the built-in chassis body's origin above the carpet in meters. */
  public static final double BUILT_IN_ORIGIN_HEIGHT_METERS = ArenaMjcf.RESTING_HEIGHT_METERS;

  private static final String ROBOT_MODEL_PREFIX = "robot_0/";
  private static final double AMBIENT_TEMP_CELSIUS = 22.0;
  private static final double SUBSTEP_SECONDS = 0.001;
  private static final double ARENA_STEP_SECONDS = 0.002;
  static final int MAX_ARENA_ROBOTS = 6;
  private static final int DRIVE_MODULES = 4;

  /** Constant draw of controllers, radio and sensors. */
  private static final double ELECTRONICS_CURRENT_AMPS = 6.0;

  private static final double NOMINAL_BUS_VOLTS = 12.0;
  private static final int BUS_BRACKET_SLICES = 64;
  private static final int BUS_BISECTION_STEPS = 46;

  /** Lowest height at which a game piece below a funnel still counts as scored. */
  private static final double THROAT_FLOOR_METERS = 0.45;

  private static final double THROAT_MARGIN_METERS = 0.12;
  private static final double DEFAULT_GAME_PIECE_RADIUS_METERS =
      ProjectileAerodynamicsPreset.FUEL_SPHERE.radiusMeters();

  private final RobotSimulationConfig config;
  private final SeasonFieldManifest manifest;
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
  private double lastAppliedBusVoltageVolts;
  private double lastTotalCurrentAmps;
  private double lastPeakMotorTempCelsius = AMBIENT_TEMP_CELSIUS;
  private BodyFrameImuModel.ImuSample lastImuSample;
  private final int robotCount;

  /** Pose and velocity per robot. Robot 0 is the one with motors, battery and IMU. */
  private final ChassisState[] robots;

  private final DriveModel[] drives;
  private final double headlessYawInertia;

  /** Adapters for drive modules FL, FR, BL, BR in registration order, then plain observers. */
  private final HardwareSimulationAdapter[] adapters;

  /** Whether an adapter has ever sent a command, so that its later zeros count as commands. */
  private final boolean[] adapterCommands;

  private MechanismActuator[] mechanisms = new MechanismActuator[0];

  private int[] mechanismActuator = new int[0];
  private int[] mechanismJoint = new int[0];
  private DoubleConsumer stepListener = time -> {};

  private final double[] bodyState = new double[NativePhysicsBridge.BODY_STATE_VALUES];
  private final DoubleConsumer physicsSubstep = this::stepInnerSubstep;
  private final DoubleConsumer odometryPublish = this::publishAdapters;

  /**
   * Static arena box obstacle.
   *
   * @param minX lower X edge in Blue-origin meters
   * @param minY lower Y edge in Blue-origin meters
   * @param maxX upper X edge in Blue-origin meters
   * @param maxY upper Y edge in Blue-origin meters
   * @param heightMeters box height above the carpet in meters
   * @deprecated Use {@link SeasonFieldManifest.FieldObstacle}, which can also float above the
   *     carpet.
   */
  @Deprecated
  public record ArenaObstacle(
      double minX, double minY, double maxX, double maxY, double heightMeters) {

    /**
     * Converts this box to the format that replaces it.
     *
     * @param name descriptive obstacle identifier
     * @return the same box
     * @throws IllegalArgumentException if a side of the box is not above zero
     */
    public SeasonFieldManifest.FieldObstacle toFieldObstacle(final String name) {
      return SeasonFieldManifest.FieldObstacle.standingOnCarpet(
          name,
          0.5 * (minX + maxX),
          0.5 * (minY + maxY),
          0.5 * (maxX - minX),
          0.5 * (maxY - minY),
          heightMeters);
    }
  }

  // Indices of the native dynamic bodies, looked up by name once at load.
  private final int[] robotBody;
  private final int[] gamePieceBody;
  private final int[] flexPanelBody;
  private final Map<String, Integer> fieldPartBody = new LinkedHashMap<>();
  private final int[] componentBody;
  private final List<String> componentBodyNames;
  private final Map<String, Integer> jointIndexByName = new HashMap<>();
  private final Map<String, Integer> actuatorIndexByName = new HashMap<>();
  private final double[] motorCommands;
  private final boolean[] motorCommandChanged;
  private final double originHeightMeters;

  private final int gamePieceCount;
  private final double gamePieceRadiusMeters;
  private final boolean[] gpActive;
  private final double[] gpX, gpY, gpZ, gpVx, gpVy, gpVz;

  /** W, X, Y and Z of the rotation of every game piece, one after the other. */
  private final double[] gpQuaternion;

  private final List<AdvantageScopePoseBridge.TelemetryPose> flexPanels = new ArrayList<>();
  private double[] flexRestX = new double[0],
      flexRestY = new double[0],
      flexRestQw = new double[0],
      flexRestQx = new double[0],
      flexRestQy = new double[0],
      flexRestQz = new double[0];
  private final int perimeterWalls;
  private double maxPerimFlexM, maxFunnelFlexDeg;
  private boolean closed;

  /** Whether MuJoCo steps at 500 Hz, in every second substep. */
  private final boolean halfRatePhysics;

  private int arenaSubstepTick;
  private double brownoutVoltageVolts;
  private double carpetFrictionScale = 1.0;

  /** Names the field part a custom robot would start in, or null for the built-in chassis. */
  private final @Nullable StartPoseCheck startPoseCheck;

  /** Whether the robot still stands where the world put it, and nobody checked that place. */
  private boolean startPoseUnchecked;

  private YapsWorld(
      final WorldSetup setup,
      final @Nullable NativePhysicsBridge nativeBridge,
      final @Nullable RobotModel robotModel) {
    this.config = setup.robot();
    this.manifest = setup.manifest();
    this.robotCount = setup.robotCount();
    this.gamePieceCount = setup.gamePieceCount();
    this.gamePieceRadiusMeters = setup.gamePieceRadiusMeters();
    this.perimeterWalls = setup.perimeterWalls();
    this.startPoseCheck =
        nativeBridge != null && robotModel != null ? new StartPoseCheck(setup, nativeBridge) : null;
    this.startPoseUnchecked = startPoseCheck != null;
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
      if (nativeBridge != null && setup.aerodynamics() == AerodynamicsMode.SATURATING_NATHAN) {
        ProjectileAerodynamicsPreset ball = ProjectileAerodynamicsPreset.FUEL_SPHERE;
        nativeBridge.setBallLift(
            gamePieceBody[i], ball.maxLiftCoefficient(), ball.liftSaturationSlope());
      }
    }
    int[] mechanismBody =
        robotModel != null ? findMechanismBodies(bodies, robotBody[0]) : new int[0];
    // A field pack may bring bodies of its own. They come after the panels.
    int panels = perimeterWalls + setup.funnelPanels();
    int[] otherBodies = findOtherBodies(bodies, robotBody, gamePieceBody, mechanismBody).toArray();
    this.flexPanelBody = IntStream.of(otherBodies).limit(panels).toArray();
    IntStream.of(otherBodies)
        .skip(panels)
        .filter(i -> !bodies.get(i).isEmpty())
        .forEach(i -> fieldPartBody.put(bodies.get(i), i));
    this.componentBody =
        robotModel != null
            ? findComponentBodies(bodies, robotModel.componentBodyNames(), mechanismBody)
            : mechanismBody;
    this.componentBodyNames =
        IntStream.of(componentBody).mapToObj(i -> withoutRobotPrefix(bodies.get(i))).toList();
    if (nativeBridge != null && robotModel != null) {
      indexRobotNames(nativeBridge.jointNames(), jointIndexByName);
      indexRobotNames(nativeBridge.actuatorNames(), actuatorIndexByName);
    }
    int actuators = nativeBridge != null ? nativeBridge.actuatorNames().size() : 0;
    this.motorCommands = new double[actuators];
    this.motorCommandChanged = new boolean[actuators];
    this.originHeightMeters =
        robotModel != null ? robotModel.originHeightMeters() : BUILT_IN_ORIGIN_HEIGHT_METERS;
    this.gpActive = new boolean[gamePieceCount];
    this.gpX = new double[gamePieceCount];
    this.gpY = new double[gamePieceCount];
    this.gpZ = new double[gamePieceCount];
    this.gpQuaternion = new double[4 * gamePieceCount];
    IntStream.range(0, gamePieceCount).forEach(this::resetGamePieceRotation);
    this.gpVx = new double[gamePieceCount];
    this.gpVy = new double[gamePieceCount];
    this.gpVz = new double[gamePieceCount];
    this.nativeBridge = nativeBridge;
    this.halfRatePhysics =
        nativeBridge != null && physicsStepSeconds(setup, robotModel) > SUBSTEP_SECONDS;
    this.brownoutVoltageVolts = config.brownoutVoltageVolts();
    this.scheduler = new SubstepSimulationScheduler();
    this.canBus = new DeterministicCanBus(setup.canBus(), config.deterministicSeed());
    this.battery = new LeadAcidBatteryModel(config.batteryPack(), AMBIENT_TEMP_CELSIUS);
    this.imuModel = new BodyFrameImuModel(config.imuPreset(), config.deterministicSeed());
    this.aerodynamicsModel =
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FUEL_SPHERE);
    this.poseBridge = setup.poseBridge();
    this.headlessYawInertia = ArenaMjcf.robotInertia(config.chassisMassKilograms(), false)[1];
    this.robots = new ChassisState[robotCount];
    this.drives = new DriveModel[robotCount];
    DriveChassis chassis =
        nativeBridge != null && robotModel != null
            ? DriveChassis.of(config, nativeBridge.massProperties(robotBody[0]), originHeightMeters)
            : DriveChassis.builtIn(config, setup.tank() != null);
    List<ArenaFieldConfig.FieldRamp> ramps = nativeBridge == null ? List.of() : setup.ramps();
    double[][] spawns = ArenaMjcf.spawnPositions(manifest);
    for (int i = 0; i < robotCount; i++) {
      this.robots[i] = new ChassisState();
      this.robots[i].setLevelPose(spawns[i][0], spawns[i][1], originHeightMeters, 0.0);
      TankDriveLayout tank = setup.tank();
      this.drives[i] =
          i == 0 && tank != null
              ? new TankDriveModel(config, tank, chassis, ramps, AMBIENT_TEMP_CELSIUS)
              : new SwerveDriveModel(config, chassis, ramps, i == 0, AMBIENT_TEMP_CELSIUS);
    }
    this.adapters = config.adapters().toArray(HardwareSimulationAdapter[]::new);
    this.adapterCommands = new boolean[adapters.length];
    this.lastBusVoltageVolts = battery.terminalVoltageVolts();
    this.lastAppliedBusVoltageVolts = this.lastBusVoltageVolts;
    this.lastImuSample =
        new BodyFrameImuModel.ImuSample(
            0.0, 0.0, BodyFrameImuModel.STANDARD_GRAVITY_MPS2, 0.0, 0.0, 0.0);
  }

  /**
   * Commands a world-frame holonomic swerve chassis velocity target (NWU) tracked through the
   * traction-limited MuJoCo wrench and coupled electrical/thermal motor model.
   *
   * <p>This puts the primary robot in velocity mode. The modules steer themselves, and module
   * voltages and angles have no effect until {@link #setDriveModuleVoltages} or {@link
   * #setDriveModuleInputs} is called. See {@link #setDriveModuleInputs} for all the rules.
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
   * Moves the primary robot to a 2D pose and keeps its current linear and angular velocity.
   *
   * <p>This moves the simulated robot itself, so do not call it when robot code resets its odometry
   * or corrects its pose with vision. The height stays the same, and the robot is set level. To
   * stop the robot as well, call {@link #setRobotPose(double, double, double, double, boolean)}
   * with {@code zeroVelocity} set to {@code true}.
   *
   * @param xMeters world-frame X position in meters
   * @param yMeters world-frame Y position in meters
   * @param yawRad world-frame yaw angle in radians (CCW positive)
   */
  public void setRobotPose(final double xMeters, final double yMeters, final double yawRad) {
    setRobotPose(xMeters, yMeters, robots[0].z, yawRad, false);
  }

  /**
   * Moves the primary robot to a 3D pose, and keeps or clears its velocity as requested.
   *
   * @param xMeters world-frame X position in meters
   * @param yMeters world-frame Y position in meters
   * @param zMeters world-frame Z position in meters
   * @param yawRad world-frame yaw angle in radians (CCW positive)
   * @param zeroVelocity {@code true} to stop the robot, {@code false} to keep its current linear
   *     and angular velocity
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
    return lastBusVoltageVolts <= brownoutVoltageVolts;
  }

  double brownoutVoltageVolts() {
    return brownoutVoltageVolts;
  }

  void setBrownoutVoltageVolts(final double volts) {
    brownoutVoltageVolts = volts;
  }

  double carpetFrictionScale() {
    return carpetFrictionScale;
  }

  /** Scales the grip between the wheels of all robots and the carpet. */
  void setCarpetFrictionScale(final double scale) {
    carpetFrictionScale = scale;
    for (DriveModel drive : drives) {
      drive.setGripScale(scale);
    }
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
    return openWithRobotModel(nativeLibraryPath, robotSetup(config, 1), robot);
  }

  /**
   * Returns the MuJoCo timestep of a world.
   *
   * <p>Many game pieces are only fast enough at 500 Hz. A custom robot keeps 1 kHz even then, so
   * that game pieces do not change how its mechanisms move or make stiff actuators unstable.
   */
  private static double physicsStepSeconds(
      final WorldSetup setup, final @Nullable RobotModel robotModel) {
    return robotModel == null && setup.gamePieceCount() > 0 ? ARENA_STEP_SECONDS : SUBSTEP_SECONDS;
  }

  /** Creates a world with a custom robot, and with game pieces if the setup has some. */
  static YapsWorld openWithRobotModel(
      final Path nativeLibraryPath, final WorldSetup setup, final RobotModel robot) {
    if (setup.robotCount() != 1) {
      throw new RobotSimConfigurationException(
          "RobotSimConfig.withRobotModel(RobotModel)",
          "a custom robot has to be the only robot, but the world has " + setup.robotCount());
    }
    RobotSimulationConfig config = setup.robot();
    double stepSeconds = physicsStepSeconds(setup, robot);
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(nativeLibraryPath, kernelConfig(setup, stepSeconds));
    try {
      if (!bridge.isMujocoEnabled()) {
        throw new IllegalStateException("A custom robot needs a native library with MuJoCo");
      }
      double[] spawn = ArenaMjcf.spawnPositions(setup.manifest())[0];
      TankDriveLayout tank = setup.tank();
      RobotPlacement placement =
          new RobotPlacement(
              ROBOT_MODEL_PREFIX,
              spawn[0],
              spawn[1],
              robot.originHeightMeters(),
              tank != null ? tank.axleSpacingMeters() : 0.5 * config.trackWidthMeters(),
              0.5 * config.trackWidthMeters(),
              config.wheelRadiusMeters(),
              tank != null ? tank.centerDropMeters() : RobotPlacement.NO_MIDDLE_WHEELS);
      String arena = setup.mjcf(stepSeconds, 0);
      loadField(setup, () -> bridge.loadMjcfWithRobot(arena, robot, placement));
      return new YapsWorld(setup, bridge, robot);
    } catch (RuntimeException ex) {
      bridge.close();
      throw ex;
    }
  }

  /** Creates a world with the built-in chassis. */
  static YapsWorld open(final Path nativeLibraryPath, final WorldSetup setup) {
    double stepSeconds = physicsStepSeconds(setup, null);
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(nativeLibraryPath, kernelConfig(setup, stepSeconds));
    try {
      String arena = setup.mjcf(stepSeconds, setup.robotCount());
      loadField(setup, () -> bridge.loadMjcf(arena));
      return new YapsWorld(setup, bridge, null);
    } catch (RuntimeException ex) {
      bridge.close();
      throw ex;
    }
  }

  /** Creates a world without MuJoCo. */
  static YapsWorld openHeadless(final WorldSetup setup) {
    return new YapsWorld(setup, null, null);
  }

  /**
   * Loads a model and names the field pack if its MJCF fragment may be the reason for a failure.
   */
  private static void loadField(final WorldSetup setup, final Runnable load) {
    try {
      load.run();
    } catch (IllegalStateException ex) {
      if (setup.fieldFragment().isEmpty()) {
        throw ex;
      }
      throw new IllegalStateException(
          "Could not load season field '"
              + setup.manifest().seasonIdentifier()
              + "'. Check its mjcfFieldFragment(): it may only hold elements that MuJoCo allows"
              + " inside <worldbody>, without a wrapper around them, and its names must be unique. "
              + ex.getMessage(),
          ex);
    }
  }

  private static PhysicsKernelConfig kernelConfig(
      final WorldSetup setup, final double stepSeconds) {
    return new PhysicsKernelConfig()
        .withSubstepSeconds(stepSeconds)
        .withDeterministicSeed(setup.robot().deterministicSeed())
        .withMaxBodies(setup.maxBodies())
        .withMaxActuators(32);
  }

  /** Reads the field pack that the robot configuration names, for a world without game pieces. */
  private static WorldSetup robotSetup(final RobotSimulationConfig config, final int robotCount) {
    return arenaSetup(
        config,
        robotCount,
        0,
        DEFAULT_GAME_PIECE_RADIUS_METERS,
        ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms(),
        List.of(),
        null);
  }

  private static WorldSetup arenaSetup(
      final RobotSimulationConfig config,
      final int robotCount,
      final int gamePieceCount,
      final double gamePieceRadiusMeters,
      final double gamePieceMassKilograms,
      final List<ArenaObstacle> obstacles,
      final @Nullable ArenaFieldSpec fieldSpec) {
    validateRobotCount(robotCount);
    SeasonFieldProvider provider = resolveFieldProvider(config.seasonFieldIdentifier());
    SeasonFieldManifest manifest = provider.manifest();
    return WorldSetup.of(
        config,
        null,
        config.vendorProfile().defaultCanBus(),
        provider,
        toFieldObstacles(obstacles),
        fieldSpec == null
            ? null
            : fieldSpec.toFieldConfig(manifest.fieldLengthMeters(), manifest.fieldWidthMeters()),
        robotCount,
        gamePieceCount,
        gamePieceRadiusMeters,
        gamePieceMassKilograms,
        AerodynamicsMode.LINEAR_MAGNUS);
  }

  static List<SeasonFieldManifest.FieldObstacle> toFieldObstacles(final List<ArenaObstacle> boxes) {
    return IntStream.range(0, boxes.size())
        .mapToObj(i -> boxes.get(i).toFieldObstacle("obstacle_" + i))
        .toList();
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
    return open(nativeLibraryPath, robotSetup(config, robotCount));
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
    return openHeadless(robotSetup(config, robotCount));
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
   * Returns the bodies whose poses are in {@link YapsWorldSnapshot#robotComponentPoses()}, in the
   * same order.
   *
   * @return immutable list of names as written in the robot's MJCF, with an empty string for a body
   *     without a name; empty for the built-in chassis
   */
  public List<String> componentBodyNames() {
    return componentBodyNames;
  }

  /**
   * Commands one actuator of the custom robot. The value takes effect at the next physics step and
   * holds until it is changed.
   *
   * <p>The value goes to MuJoCo unchanged, so the actuator in the MJCF decides what it means: a
   * {@code <position>} actuator takes a target position, a {@code <motor>} a force or torque.
   * Commands start at zero. These commands do not draw battery current, unlike the motors of {@code
   * RobotSimConfig.withMechanisms(...)}.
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
   * Connects the motors of the custom robot's joints and sends them their starting positions.
   *
   * @throws IllegalArgumentException if an actuator or joint does not exist, or if the actuator
   *     would not apply the force of the motor unchanged to that joint
   */
  void setMechanisms(final List<MechanismActuator> motors) {
    int[] actuators = new int[motors.size()];
    int[] joints = new int[motors.size()];
    for (int i = 0; i < actuators.length; i++) {
      String actuator = motors.get(i).actuatorName();
      String joint = motors.get(i).jointName();
      actuators[i] = requireIndex(actuatorIndexByName, actuator, "actuator");
      joints[i] = requireIndex(jointIndexByName, joint, "slide or hinge joint");
      requirePlainMotor(actuators[i], actuator, joint);
      for (int other = 0; other < i; other++) {
        if (actuators[other] == actuators[i]) {
          throw new IllegalArgumentException(
              "Two mechanisms use the actuator '"
                  + actuator
                  + "'. Motors on one gearbox are one mechanism with a higher motor count");
        }
      }
    }
    mechanisms = motors.toArray(MechanismActuator[]::new);
    mechanismActuator = actuators;
    mechanismJoint = joints;
    publishMechanisms(0.0);
  }

  private void requirePlainMotor(final int index, final String actuator, final String joint) {
    ActuatorProperties properties = Objects.requireNonNull(nativeBridge).actuatorProperties(index);
    String problem = null;
    if (!properties.motor()) {
      problem =
          "is not a <motor>, so it would not take the force of the motor as a force. Change it to"
              + " <motor name=\""
              + actuator
              + "\" joint=\""
              + joint
              + "\"/>";
    } else if (!properties.jointName().equals(ROBOT_MODEL_PREFIX + joint)) {
      problem =
          "does not drive the joint '"
              + joint
              + "', but '"
              + withoutRobotPrefix(properties.jointName())
              + "'";
    } else if (properties.gear() != 1.0) {
      problem =
          "has gear=\""
              + properties.gear()
              + "\", which would count the reduction twice. Remove the gear from the MJCF, and give"
              + " the reduction only to the mechanism";
    }
    if (problem != null) {
      throw new IllegalArgumentException("The actuator '" + actuator + "' " + problem);
    }
  }

  void setStepListener(final DoubleConsumer listener) {
    stepListener = listener;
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
    swerveDrive(robotIndex)
        .setVelocityTarget(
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
   * @param zeroVelocity {@code true} to stop the robot, {@code false} to keep its current linear
   *     and angular velocity
   */
  public void setRobotPose(
      final int robotIndex,
      final double xMeters,
      final double yMeters,
      final double zMeters,
      final double yawRad,
      final boolean zeroVelocity) {
    validateRobotIndex(robotIndex);
    requireFinite(xMeters, "xMeters");
    requireFinite(yMeters, "yMeters");
    requireFinite(zMeters, "zMeters");
    requireFinite(yawRad, "yawRad");
    ChassisState robot = robots[robotIndex];
    if (startPoseCheck != null) {
      ChassisState wanted = new ChassisState();
      wanted.setLevelPose(xMeters, yMeters, zMeters, yawRad);
      startPoseCheck.requireFree(robotBody[robotIndex], wanted, "SimWorld.setSimPose(...)");
      startPoseUnchecked = false;
    }
    robot.setLevelPose(xMeters, yMeters, zMeters, yawRad);
    if (zeroVelocity) {
      clearMotion(robotIndex);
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

  private void clearMotion(final int robotIndex) {
    robots[robotIndex].stop();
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

  double batteryVoltageVolts() {
    return lastBusVoltageVolts;
  }

  double lastAppliedBusVoltageVolts() {
    return lastAppliedBusVoltageVolts;
  }

  boolean isNativePhysicsActive() {
    return nativeBridge != null && nativeBridge.isMujocoEnabled();
  }

  /** Sets the velocity of a robot to zero. Its pose and its drive command stay as they are. */
  void stopRobot(final int robotIndex) {
    validateRobotIndex(robotIndex);
    clearMotion(robotIndex);
    if (nativeBridge != null && nativeBridge.isMujocoEnabled()) {
      nativeBridge.setBodyVelocity(robotBody[robotIndex], 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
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
   * Drives the primary robot with a voltage and a steering angle for each swerve module.
   *
   * <p>Angles are in the robot frame: 0 points forward (+X), +pi/2 points left (+Y). Modules turn
   * to their angle at once. Voltages and angles hold until they are changed.
   *
   * <p>The primary robot is either in velocity mode or in voltage mode, and the last call decides:
   *
   * <ul>
   *   <li>{@link #setHolonomicDriveTarget} selects velocity mode. YAPS steers the modules itself
   *       and ignores module voltages and angles, but remembers them.
   *   <li>This method and {@link #setDriveModuleVoltages} select voltage mode and drop the velocity
   *       target. A new world starts in voltage mode with 0 V and all modules at 0 rad.
   *   <li>{@link #setDriveModuleAngles} and registered {@link HardwareSimulationAdapter}s never
   *       change the mode. Their values are used while voltage mode is active.
   * </ul>
   *
   * <p>Once a registered adapter has sent a voltage other than zero, it sets the voltage of its
   * module at every 1 kHz substep and replaces the value given here.
   *
   * <p>Steered wheels resist sliding sideways as far as their grip allows. This starts with the
   * first angle other than 0 rad. A robot whose modules were never turned keeps the simpler
   * straight-ahead model, in which only rolling losses slow a sideways slide.
   *
   * @param frontLeftVolts front-left drive motor voltage
   * @param frontRightVolts front-right drive motor voltage
   * @param backLeftVolts back-left drive motor voltage
   * @param backRightVolts back-right drive motor voltage
   * @param frontLeftSteerRad front-left module angle in radians
   * @param frontRightSteerRad front-right module angle in radians
   * @param backLeftSteerRad back-left module angle in radians
   * @param backRightSteerRad back-right module angle in radians
   * @throws IllegalArgumentException if a value is not finite; nothing changes in that case
   */
  public void setDriveModuleInputs(
      final double frontLeftVolts,
      final double frontRightVolts,
      final double backLeftVolts,
      final double backRightVolts,
      final double frontLeftSteerRad,
      final double frontRightSteerRad,
      final double backLeftSteerRad,
      final double backRightSteerRad) {
    requireFiniteVoltages(frontLeftVolts, frontRightVolts, backLeftVolts, backRightVolts);
    setDriveModuleAngles(
        frontLeftSteerRad, frontRightSteerRad, backLeftSteerRad, backRightSteerRad);
    setDriveModuleVoltages(frontLeftVolts, frontRightVolts, backLeftVolts, backRightVolts);
  }

  /**
   * Points the four swerve modules of the primary robot without changing their voltages.
   *
   * <p>Call this once per robot period when registered {@link HardwareSimulationAdapter}s supply
   * the voltages. It does not leave velocity mode; see {@link #setDriveModuleInputs}.
   *
   * @param frontLeftSteerRad front-left module angle in radians, 0 forward and +pi/2 left
   * @param frontRightSteerRad front-right module angle in radians
   * @param backLeftSteerRad back-left module angle in radians
   * @param backRightSteerRad back-right module angle in radians
   * @throws IllegalArgumentException if an angle is not finite; nothing changes in that case
   */
  public void setDriveModuleAngles(
      final double frontLeftSteerRad,
      final double frontRightSteerRad,
      final double backLeftSteerRad,
      final double backRightSteerRad) {
    requireFinite(frontLeftSteerRad, "frontLeftSteerRad");
    requireFinite(frontRightSteerRad, "frontRightSteerRad");
    requireFinite(backLeftSteerRad, "backLeftSteerRad");
    requireFinite(backRightSteerRad, "backRightSteerRad");
    SwerveDriveModel drive = swerveDrive(0);
    drive.setModuleAngle(0, frontLeftSteerRad);
    drive.setModuleAngle(1, frontRightSteerRad);
    drive.setModuleAngle(2, backLeftSteerRad);
    drive.setModuleAngle(3, backRightSteerRad);
  }

  /**
   * Sets the commanded voltage for all four swerve drive modules (FL, FR, BL, BR).
   *
   * <p>The modules keep their latest angles, which are 0 rad (straight ahead) until {@link
   * #setDriveModuleAngles} or {@link #setDriveModuleInputs} changes them. This selects voltage
   * mode; see {@link #setDriveModuleInputs}.
   *
   * @param frontLeftVolts front-left drive motor voltage
   * @param frontRightVolts front-right drive motor voltage
   * @param backLeftVolts back-left drive motor voltage
   * @param backRightVolts back-right drive motor voltage
   * @throws IllegalArgumentException if a voltage is not finite; nothing changes in that case
   */
  public void setDriveModuleVoltages(
      final double frontLeftVolts,
      final double frontRightVolts,
      final double backLeftVolts,
      final double backRightVolts) {
    requireFiniteVoltages(frontLeftVolts, frontRightVolts, backLeftVolts, backRightVolts);
    SwerveDriveModel drive = swerveDrive(0);
    drive.useOpenLoopVoltage();
    drive.setVoltage(0, frontLeftVolts);
    drive.setVoltage(1, frontRightVolts);
    drive.setVoltage(2, backLeftVolts);
    drive.setVoltage(3, backRightVolts);
  }

  /** Returns whether robot 0 has a tank drive instead of swerve modules. */
  boolean hasTankDrive() {
    return drives[0] instanceof TankDriveModel;
  }

  /** Sets the voltage of the motors on each side of a tank drive. */
  void setTankVoltages(final double leftVolts, final double rightVolts) {
    requireFinite(leftVolts, "leftVolts");
    requireFinite(rightVolts, "rightVolts");
    drives[0].setVoltage(TankDriveModel.LEFT, leftVolts);
    drives[0].setVoltage(TankDriveModel.RIGHT, rightVolts);
  }

  private SwerveDriveModel swerveDrive(final int robotIndex) {
    if (drives[robotIndex] instanceof SwerveDriveModel swerve) {
      return swerve;
    }
    throw new IllegalStateException(
        "Robot " + robotIndex + " has a tank drive, not swerve modules");
  }

  private static void requireFiniteVoltages(
      final double frontLeftVolts,
      final double frontRightVolts,
      final double backLeftVolts,
      final double backRightVolts) {
    requireFinite(frontLeftVolts, "frontLeftVolts");
    requireFinite(frontRightVolts, "frontRightVolts");
    requireFinite(backLeftVolts, "backLeftVolts");
    requireFinite(backRightVolts, "backRightVolts");
  }

  /**
   * Returns the drive rotor position of one swerve module of the primary robot.
   *
   * @param moduleIndex 0 front left, 1 front right, 2 back left, 3 back right
   * @return continuous rotor position before the gearbox in radians
   */
  public double driveModuleRotorPositionRadians(final int moduleIndex) {
    return drives[0].rotorPosition(requireDriveInput(moduleIndex));
  }

  /**
   * Returns the drive rotor velocity of one swerve module of the primary robot.
   *
   * @param moduleIndex 0 front left, 1 front right, 2 back left, 3 back right
   * @return rotor velocity before the gearbox in rad/s
   */
  public double driveModuleRotorVelocityRadPerSec(final int moduleIndex) {
    return drives[0].rotorVelocity(requireDriveInput(moduleIndex));
  }

  /**
   * Returns the drive motor stator current of one swerve module of the primary robot.
   *
   * @param moduleIndex 0 front left, 1 front right, 2 back left, 3 back right
   * @return stator current in amps, with the sign of the motor torque
   */
  public double driveModuleStatorCurrentAmps(final int moduleIndex) {
    return drives[0].statorCurrentAmps(requireDriveInput(moduleIndex));
  }

  /**
   * Returns the simulated time since this world was created.
   *
   * @return simulated time in seconds
   */
  public double simulationTimeSeconds() {
    return scheduler.simulatedTimeSeconds();
  }

  /**
   * Returns the adapters registered with {@code withHardwareAdapter(...)}, in registration order.
   * The first four belong to the front left, front right, back left and back right modules.
   *
   * @return immutable list of adapters
   */
  public List<HardwareSimulationAdapter> hardwareAdapters() {
    return config.adapters();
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
    return manifest;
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
    advanceRobotPeriod();
    return snapshot();
  }

  /** Advances by one robot period without creating a snapshot. */
  void advanceRobotPeriod() {
    if (closed) {
      throw new IllegalStateException("YapsWorld has already been closed");
    }
    // Not in the constructor, so that a robot can be moved away from the place it is put at first.
    if (startPoseUnchecked && startPoseCheck != null) {
      startPoseCheck.requireFree(
          robotBody[0], robots[0], "RobotSimConfig.withRobotModel(RobotModel)");
      startPoseUnchecked = false;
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
        System.arraycopy(bodyState, 3, gpQuaternion, 4 * i, 4);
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
        if (k < perimeterWalls)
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
  }

  /** Returns the state after the latest step, including poses set since then. */
  YapsWorldSnapshot snapshot() {
    AdvantageScopePoseBridge.TelemetryPose bluePose = robots[0].pose();
    AdvantageScopePoseBridge.TelemetryPose centerPose = poseBridge.toCenterOrigin(bluePose);

    int contacts = nativeBridge != null ? nativeBridge.activeContactCount() : 0;
    boolean mujocoActive = isNativePhysicsActive();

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
        originHeightMeters,
        componentPoses(bluePose));
  }

  /** Returns the names of the moving bodies that the field pack brought, in MJCF order. */
  List<String> fieldPartNames() {
    return List.copyOf(fieldPartBody.keySet());
  }

  /** Returns the Blue-origin pose of a moving body of the field pack. */
  AdvantageScopePoseBridge.TelemetryPose fieldPartPose(final String name) {
    var body = requireNativeBridge().readBodySnapshot(fieldPartIndex(name));
    return new AdvantageScopePoseBridge.TelemetryPose(
        body.positionXMeters(),
        body.positionYMeters(),
        body.positionZMeters(),
        body.quaternionW(),
        body.quaternionX(),
        body.quaternionY(),
        body.quaternionZ());
  }

  /** Moves a loose body of the field pack to a Blue-origin pose and stops it. */
  void setFieldPartPose(final String name, final AdvantageScopePoseBridge.TelemetryPose pose) {
    int index = fieldPartIndex(name);
    NativePhysicsBridge bridge = requireNativeBridge();
    try {
      bridge.setBodyPose(
          index,
          pose.xMeters(),
          pose.yMeters(),
          pose.zMeters(),
          pose.qw(),
          pose.qx(),
          pose.qy(),
          pose.qz(),
          true);
    } catch (IllegalStateException ex) {
      throw new IllegalArgumentException(
          "Cannot move field part '" + name + "'. Only a body with a <freejoint/> can be moved.",
          ex);
    }
  }

  /** Sets the velocity of a loose body of the field pack along and about the field axes. */
  void setFieldPartVelocity(
      final String name,
      final double vx,
      final double vy,
      final double vz,
      final double wx,
      final double wy,
      final double wz) {
    requireNativeBridge().setBodyVelocity(fieldPartIndex(name), vx, vy, vz, wx, wy, wz);
  }

  private int fieldPartIndex(final String name) {
    Integer index = fieldPartBody.get(name);
    if (index == null) {
      throw new IllegalArgumentException(
          "The field has no moving part '" + name + "'. It has " + fieldPartBody.keySet());
    }
    return index;
  }

  private NativePhysicsBridge requireNativeBridge() {
    if (closed) {
      throw new IllegalStateException("YapsWorld has been closed");
    }
    return Objects.requireNonNull(nativeBridge, "A field part exists only with MuJoCo");
  }

  /** Returns the pose of each component relative to a pose of the custom robot's root body. */
  List<AdvantageScopePoseBridge.TelemetryPose> componentPoses(
      final AdvantageScopePoseBridge.TelemetryPose robotPose) {
    if (nativeBridge == null || componentBody.length == 0) {
      return List.of();
    }
    List<AdvantageScopePoseBridge.TelemetryPose> poses = new ArrayList<>(componentBody.length);
    for (int index : componentBody) {
      var body = nativeBridge.readBodySnapshot(index);
      poses.add(
          new AdvantageScopePoseBridge.TelemetryPose(
                  body.positionXMeters(),
                  body.positionYMeters(),
                  body.positionZMeters(),
                  body.quaternionW(),
                  body.quaternionX(),
                  body.quaternionY(),
                  body.quaternionZ())
              .relativeTo(robotPose));
    }
    return poses;
  }

  @Override
  public void close() {
    if (!closed) {
      // Throws on a wrong thread. The world then stays open for its own thread to close.
      if (nativeBridge != null) {
        nativeBridge.close();
      }
      closed = true;
    }
  }

  /** Advances motors, battery, wheel forces, MuJoCo and the IMU by one 1 kHz substep. */
  private double solveEquilibriumBusVoltage(
      final ChassisState chassis, final DriveModel drive, final boolean onCarpet) {
    if (!drive.prepareElectricalPreview(chassis, onCarpet)) {
      return battery.previewTerminalVoltageVolts(ELECTRONICS_CURRENT_AMPS, SUBSTEP_SECONDS);
    }
    if (busKirchhoffResidual(drive, 0.0) >= 0.0) {
      return 0.0;
    }
    double high = Math.max(16.0, lastBusVoltageVolts + 4.0);
    while (busKirchhoffResidual(drive, high) < 0.0) {
      high *= 2.0;
    }
    // Scan downward from the unloaded/regenerative ceiling so constant-power buck loads select the
    // physical high-voltage operating point above any low-voltage fold.
    double sliceStep = high / BUS_BRACKET_SLICES;
    double upper = high;
    double upperResidual = busKirchhoffResidual(drive, upper);
    double low = 0.0;
    for (int slice = BUS_BRACKET_SLICES - 1; slice >= 0; slice--) {
      double lower = slice * sliceStep;
      double lowerResidual = busKirchhoffResidual(drive, lower);
      if (lowerResidual <= 0.0 && upperResidual >= 0.0) {
        low = lower;
        high = upper;
        break;
      }
      upper = lower;
      upperResidual = lowerResidual;
    }
    for (int iter = 0; iter < BUS_BISECTION_STEPS; iter++) {
      double mid = 0.5 * (low + high);
      if (busKirchhoffResidual(drive, mid) <= 0.0) {
        low = mid;
      } else {
        high = mid;
      }
    }
    return 0.5 * (low + high);
  }

  private double busKirchhoffResidual(final DriveModel drive, final double candidateBusVolts) {
    double brownoutScale = Math.clamp(candidateBusVolts - brownoutVoltageVolts, 0.0, 1.0);
    double totalCurrent =
        ELECTRONICS_CURRENT_AMPS
            + drive.previewPreparedSupplyCurrentAmps(candidateBusVolts, brownoutScale)
            + mechanismSupplyCurrentAmps(candidateBusVolts, brownoutScale);
    return candidateBusVolts - battery.previewTerminalVoltageVolts(totalCurrent, SUBSTEP_SECONDS);
  }

  private double mechanismSupplyCurrentAmps(final double busVolts, final double outputScale) {
    double total = 0.0;
    for (MechanismActuator mechanism : mechanisms) {
      total += mechanism.supplyCurrentAmps(busVolts, outputScale);
    }
    return total;
  }

  private void publishMechanisms(final double simTimeSeconds) {
    for (int i = 0; i < mechanisms.length; i++) {
      NativePhysicsBridge bridge = Objects.requireNonNull(nativeBridge);
      mechanisms[i].publishState(
          bridge.jointPosition(mechanismJoint[i]),
          bridge.jointVelocity(mechanismJoint[i]),
          lastBusVoltageVolts,
          simTimeSeconds);
    }
  }

  void stepInnerSubstep(final double simTimeSeconds) {
    ChassisState chassis = robots[0];
    DriveModel drive = drives[0];
    boolean live = nativeBridge != null && nativeBridge.isMujocoEnabled();

    for (int i = 0; i < mechanisms.length; i++) {
      mechanisms[i].readCommand(
          Objects.requireNonNull(nativeBridge).jointVelocity(mechanismJoint[i]), simTimeSeconds);
    }
    // Solve the coupled instantaneous DC-bus Kirchhoff Current Law equilibrium before stepping
    // thermal, rotor and battery states so stiff high-current loads cannot flip the bus every 1 ms.
    double equilibriumBusVolts = solveEquilibriumBusVoltage(chassis, drive, !live);
    lastAppliedBusVoltageVolts = equilibriumBusVolts;
    // Drive output fades to zero over the last volt above the brownout cutoff.
    double brownoutScale = Math.clamp(equilibriumBusVolts - brownoutVoltageVolts, 0.0, 1.0);
    drive.step(chassis, equilibriumBusVolts, brownoutScale, !live, SUBSTEP_SECONDS);
    for (int i = 0; i < mechanisms.length; i++) {
      motorCommands[mechanismActuator[i]] = mechanisms[i].step(equilibriumBusVolts, brownoutScale);
      motorCommandChanged[mechanismActuator[i]] = true;
    }
    // Braking returns energy, so the motors' share of the bus current can be negative.
    lastTotalCurrentAmps =
        ELECTRONICS_CURRENT_AMPS
            + drive.supplyCurrentAmps()
            + mechanismSupplyCurrentAmps(equilibriumBusVolts, brownoutScale);
    lastPeakMotorTempCelsius = drive.peakWindingCelsius();
    lastBusVoltageVolts = battery.step(lastTotalCurrentAmps, SUBSTEP_SECONDS);

    double physicsStepSeconds = SUBSTEP_SECONDS;
    if (halfRatePhysics) {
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
    publishMechanisms(simTimeSeconds);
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
    stepListener.accept(simTimeSeconds);
  }

  private void applyWrench(final int robotIndex) {
    DriveModel drive = drives[robotIndex];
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
  private void moveOnFlatCarpet(final ChassisState chassis, final DriveModel drive) {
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
          drives[0].statorCurrentAmps(module),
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

  private int requireDriveInput(final int moduleIndex) {
    int last = drives[0].inputCount() - 1;
    if (moduleIndex < 0 || moduleIndex > last) {
      throw new IllegalArgumentException(
          "moduleIndex must be in [0, " + last + "]: " + moduleIndex);
    }
    return moduleIndex;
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

  /**
   * Finds the bodies below the root of the custom robot. MuJoCo numbers them right after the root,
   * and attaching the robot adds the prefix to all names, but leaves unnamed bodies without one.
   */
  private static int[] findMechanismBodies(final List<String> bodies, final int rootBody) {
    return IntStream.range(rootBody + 1, bodies.size())
        .takeWhile(i -> bodies.get(i).isEmpty() || bodies.get(i).startsWith(ROBOT_MODEL_PREFIX))
        .toArray();
  }

  private static int[] findComponentBodies(
      final List<String> bodies, final List<String> requested, final int[] mechanismBodies) {
    if (requested.isEmpty()) {
      return mechanismBodies;
    }
    Map<String, Integer> indexByName = new HashMap<>();
    for (int i : mechanismBodies) {
      if (!bodies.get(i).isEmpty()) {
        indexByName.put(withoutRobotPrefix(bodies.get(i)), i);
      }
    }
    return requested.stream()
        .mapToInt(name -> requireIndex(indexByName, name, "body below its root"))
        .toArray();
  }

  private static String withoutRobotPrefix(final String name) {
    return name.startsWith(ROBOT_MODEL_PREFIX) ? name.substring(ROBOT_MODEL_PREFIX.length()) : name;
  }

  /** Returns all bodies that belong neither to a robot nor to a game piece. */
  private static IntStream findOtherBodies(
      final List<String> bodies,
      final int[] robots,
      final int[] gamePieces,
      final int[] mechanisms) {
    boolean[] other = new boolean[bodies.size()];
    for (int[] group : List.of(robots, gamePieces, mechanisms)) {
      for (int index : group) {
        if (index < other.length) {
          other[index] = true;
        }
      }
    }
    return IntStream.range(0, bodies.size()).filter(i -> !other[i]);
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
   * Creates a live arena with several robots, a pool of game pieces and four rigid walls.
   *
   * <p>MuJoCo steps at 500 Hz when the arena has game pieces and at 1 kHz when it has none.
   *
   * @param config validated robot simulation configuration
   * @param nativeLibraryPath absolute path to the {@code yaps_native} shared library
   * @param robotCount number of simulated robots in {@code [1, 6]}
   * @param gamePieceCount number of game pieces in the pool, all parked off the field at first
   * @param gamePieceRadiusMeters radius of each spherical game piece in meters
   * @param gamePieceMassKilograms nominal mass of each game piece in kilograms
   * @param obstacles static boxes in addition to those of the season field, or null for none
   * @return live arena world
   */
  public static YapsWorld createArena(
      final RobotSimulationConfig config,
      final Path nativeLibraryPath,
      final int robotCount,
      final int gamePieceCount,
      final double gamePieceRadiusMeters,
      final double gamePieceMassKilograms,
      final List<ArenaObstacle> obstacles) {
    return createArena(
        config,
        nativeLibraryPath,
        robotCount,
        gamePieceCount,
        gamePieceRadiusMeters,
        gamePieceMassKilograms,
        obstacles,
        null);
  }

  /**
   * Creates a live arena with compliant walls, Bump ramps, Hub funnels and nets.
   *
   * <p>MuJoCo steps at 500 Hz when the arena has game pieces and at 1 kHz when it has none.
   *
   * @param config validated robot simulation configuration
   * @param nativeLibraryPath absolute path to the {@code yaps_native} shared library
   * @param robotCount number of simulated robots in {@code [1, 6]}
   * @param gamePieceCount number of game pieces in the pool, all parked off the field at first
   * @param gamePieceRadiusMeters radius of each spherical game piece in meters
   * @param gamePieceMassKilograms nominal mass of each game piece in kilograms
   * @param obstacles static boxes in addition to those of the season field, or null for none
   * @param fieldSpec compliant field structures, or null for those of the season field
   * @return live arena world
   */
  public static YapsWorld createArena(
      final RobotSimulationConfig config,
      final Path nativeLibraryPath,
      final int robotCount,
      final int gamePieceCount,
      final double gamePieceRadiusMeters,
      final double gamePieceMassKilograms,
      final List<ArenaObstacle> obstacles,
      final @Nullable ArenaFieldSpec fieldSpec) {
    return open(
        nativeLibraryPath,
        arenaSetup(
            config,
            robotCount,
            gamePieceCount,
            gamePieceRadiusMeters,
            gamePieceMassKilograms,
            obstacles == null ? List.of() : obstacles,
            fieldSpec));
  }

  /**
   * Creates an arena without MuJoCo. Robots move on a flat carpet and nothing collides.
   *
   * @param config validated robot simulation configuration
   * @param robotCount number of simulated robots in {@code [1, 6]}
   * @param gamePieceCount number of game pieces in the pool
   * @param gamePieceRadiusMeters radius of each spherical game piece in meters
   * @return headless arena world
   */
  public static YapsWorld createHeadlessArena(
      final RobotSimulationConfig config,
      final int robotCount,
      final int gamePieceCount,
      final double gamePieceRadiusMeters) {
    return openHeadless(
        arenaSetup(
            config,
            robotCount,
            gamePieceCount,
            gamePieceRadiusMeters,
            ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms(),
            List.of(),
            null));
  }

  /**
   * Returns the radius shared by all game pieces.
   *
   * @return game piece radius in meters
   */
  public double gamePieceRadiusMeters() {
    return gamePieceRadiusMeters;
  }

  /**
   * Returns the size of the game piece pool, counting parked pieces.
   *
   * @return number of game pieces in this world
   */
  public int gamePieceCount() {
    return gamePieceCount;
  }

  /**
   * Returns whether a game piece is in play rather than parked.
   *
   * @param index zero-based game piece index
   * @return {@code true} when the piece is in play, {@code false} when parked or out of range
   */
  public boolean isGamePieceActive(final int index) {
    return index >= 0 && index < gamePieceCount && gpActive[index];
  }

  /**
   * Places a game piece in play.
   *
   * @param index zero-based game piece index
   * @param x Blue-origin X of the piece center in meters
   * @param y Blue-origin Y of the piece center in meters
   * @param z height of the piece center above the carpet in meters
   * @param zeroVelocity {@code true} to stop the piece, {@code false} to keep its current velocity
   */
  public void setGamePiecePose(
      final int index, final double x, final double y, final double z, final boolean zeroVelocity) {
    if (index < 0 || index >= gamePieceCount) throw new IllegalArgumentException("gp: " + index);
    gpActive[index] = true;
    gpX[index] = x;
    gpY[index] = y;
    gpZ[index] = z;
    resetGamePieceRotation(index);
    if (zeroVelocity) {
      gpVx[index] = 0;
      gpVy[index] = 0;
      gpVz[index] = 0;
    }
    if (nativeBridge != null)
      nativeBridge.setBodyPose(gamePieceBody[index], x, y, z, 1, 0, 0, 0, zeroVelocity);
  }

  /**
   * Launches a game piece without spin.
   *
   * @param index zero-based game piece index
   * @param x start X in Blue-origin meters
   * @param y start Y in Blue-origin meters
   * @param z start height above the carpet in meters
   * @param vx X velocity in m/s
   * @param vy Y velocity in m/s
   * @param vz Z velocity in m/s
   */
  public void launchGamePiece(
      final int index,
      final double x,
      final double y,
      final double z,
      final double vx,
      final double vy,
      final double vz) {
    launchGamePiece(index, x, y, z, vx, vy, vz, 0.0, 0.0, 0.0);
  }

  /**
   * Launches a spinning game piece. Spin bends the flight through Magnus lift.
   *
   * <p>All axes are Blue-origin world axes. For a shot along +X, backspin is a negative {@code wy}.
   *
   * @param index zero-based game piece index
   * @param x start X in Blue-origin meters
   * @param y start Y in Blue-origin meters
   * @param z start height above the carpet in meters
   * @param vx X velocity in m/s
   * @param vy Y velocity in m/s
   * @param vz Z velocity in m/s
   * @param wx angular velocity about X in rad/s
   * @param wy angular velocity about Y in rad/s
   * @param wz angular velocity about Z in rad/s
   */
  public void launchGamePiece(
      final int index,
      final double x,
      final double y,
      final double z,
      final double vx,
      final double vy,
      final double vz,
      final double wx,
      final double wy,
      final double wz) {
    setGamePiecePose(index, x, y, z, false);
    gpVx[index] = vx;
    gpVy[index] = vy;
    gpVz[index] = vz;
    if (nativeBridge != null)
      nativeBridge.setBodyVelocity(gamePieceBody[index], vx, vy, vz, wx, wy, wz);
  }

  /**
   * Takes a game piece out of play and moves it to the shelf far outside the field.
   *
   * <p>The center of the piece goes to {@code z = +50.05 m}, just above the {@code parking_floor}
   * box at {@code z = +49.85 m}. An index out of range does nothing.
   *
   * @param index zero-based game piece index
   */
  public void parkGamePiece(final int index) {
    if (index < 0 || index >= gamePieceCount) return;
    gpActive[index] = false;
    double[] parked = ArenaMjcf.parkingPosition(index);
    double px = parked[0], py = parked[1], pz = parked[2];
    gpX[index] = px;
    gpY[index] = py;
    gpZ[index] = pz;
    resetGamePieceRotation(index);
    gpVx[index] = 0;
    gpVy[index] = 0;
    gpVz[index] = 0;
    if (nativeBridge != null)
      nativeBridge.setBodyPose(gamePieceBody[index], px, py, pz, 1, 0, 0, 0, true);
  }

  /**
   * Returns the latest position of a game piece. The rotation is always the identity.
   *
   * @param index zero-based game piece index
   * @return Blue-origin telemetry pose
   */
  public AdvantageScopePoseBridge.TelemetryPose gamePiecePoseBlueOrigin(final int index) {
    return new AdvantageScopePoseBridge.TelemetryPose(
        gpX[index], gpY[index], gpZ[index], 1, 0, 0, 0);
  }

  /** Returns the latest position and rotation of a game piece from the Blue origin. */
  AdvantageScopePoseBridge.TelemetryPose orientedGamePiecePoseBlueOrigin(final int index) {
    int q = 4 * index;
    return new AdvantageScopePoseBridge.TelemetryPose(
        gpX[index],
        gpY[index],
        gpZ[index],
        gpQuaternion[q],
        gpQuaternion[q + 1],
        gpQuaternion[q + 2],
        gpQuaternion[q + 3]);
  }

  /**
   * Returns {@link NativePhysicsBridge#fluidCoefficients} of a game piece in a world with MuJoCo.
   */
  double[] gamePieceFluidCoefficients(final int index) {
    return Objects.requireNonNull(nativeBridge).fluidCoefficients(gamePieceBody[index]);
  }

  /** A piece that is placed, launched or parked starts without rotation. */
  private void resetGamePieceRotation(final int index) {
    Arrays.fill(gpQuaternion, 4 * index, 4 * index + 4, 0.0);
    gpQuaternion[4 * index] = 1.0;
  }

  /**
   * Returns the Blue-origin poses of all game pieces in play.
   *
   * @return active game piece poses
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> activeGamePiecePosesBlueOrigin() {
    var o = new ArrayList<AdvantageScopePoseBridge.TelemetryPose>();
    for (int i = 0; i < gamePieceCount; i++) if (gpActive[i]) o.add(gamePiecePoseBlueOrigin(i));
    return List.copyOf(o);
  }

  /**
   * Returns the Center-origin poses of all game pieces in play.
   *
   * @return active game piece poses
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> activeGamePiecePosesCenterOrigin() {
    return activeGamePiecePosesBlueOrigin().stream().map(poseBridge::toCenterOrigin).toList();
  }

  /**
   * Returns the Blue-origin poses of all robots.
   *
   * @return one pose per robot, in index order
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> allRobotPosesBlueOrigin() {
    var o = new ArrayList<AdvantageScopePoseBridge.TelemetryPose>(robotCount);
    for (int i = 0; i < robotCount; i++) o.add(robotPoseBlueOrigin(i));
    return List.copyOf(o);
  }

  /**
   * Returns the Center-origin poses of all robots.
   *
   * @return one pose per robot, in index order
   */
  public List<AdvantageScopePoseBridge.TelemetryPose> allRobotPosesCenterOrigin() {
    return allRobotPosesBlueOrigin().stream().map(poseBridge::toCenterOrigin).toList();
  }

  /**
   * Parks active balls that dropped into a Hub funnel throat, and balls that left the field.
   *
   * <p>A ball counts as out of bounds when it is more than 0.25 m outside the field rectangle. It
   * adds to the returned count but not to {@code outAlliances}, so read the number of scored balls
   * from the entries this call adds to {@code outAlliances}.
   *
   * @param funnels Hub funnels to check
   * @param outAlliances receives {@link ArenaFieldSpec.HubFunnel#alliance()} for each captured
   *     ball, which is {@code "BLUE"} or {@code "RED"} for {@link
   *     ArenaFieldSpec#rebuilt2026Default}
   * @return number of funnel-captured balls plus number of out-of-bounds balls parked by this call
   */
  public int pollFunnelCaptures(
      final List<ArenaFieldSpec.HubFunnel> funnels, final List<String> outAlliances) {
    int count = 0;
    for (int i = 0; i < gamePieceCount; i++) {
      ArenaFieldSpec.HubFunnel funnel = funnels == null ? null : capturingHub(i, funnels);
      if (funnel != null) {
        parkGamePiece(i);
        outAlliances.add(funnel.alliance());
        count++;
      } else if (isOutOfBounds(i)) {
        parkGamePiece(i);
        count++;
      }
    }
    return count;
  }

  private ArenaFieldSpec.@Nullable HubFunnel capturingHub(
      final int index, final List<ArenaFieldSpec.HubFunnel> funnels) {
    for (ArenaFieldSpec.HubFunnel funnel : funnels) {
      if (isInThroat(
          index,
          funnel.xCenter(),
          funnel.yCenter(),
          THROAT_FLOOR_METERS,
          funnel.throatHeightM(),
          funnel.throatRadiusM())) {
        return funnel;
      }
    }
    return null;
  }

  /** Returns the funnel whose throat an active game piece is in, or null. */
  ArenaFieldConfig.@Nullable ScoringFunnel capturingFunnel(
      final int index, final List<ArenaFieldConfig.ScoringFunnel> funnels) {
    for (ArenaFieldConfig.ScoringFunnel funnel : funnels) {
      // A low funnel needs a lower limit, or a piece falls past it between two robot periods.
      double lowest =
          Math.min(THROAT_FLOOR_METERS, funnel.throatHeightMeters() - THROAT_MARGIN_METERS);
      if (isInThroat(
          index,
          funnel.centerXMeters(),
          funnel.centerYMeters(),
          lowest,
          funnel.throatHeightMeters(),
          funnel.throatRadiusMeters())) {
        return funnel;
      }
    }
    return null;
  }

  private boolean isInThroat(
      final int index,
      final double centerX,
      final double centerY,
      final double lowest,
      final double throatHeight,
      final double throatRadius) {
    return gpActive[index]
        && gpZ[index] >= lowest
        && gpZ[index] <= throatHeight + 0.12
        && Math.hypot(gpX[index] - centerX, gpY[index] - centerY) <= throatRadius + 0.10;
  }

  /** Returns whether an active game piece is more than 0.25 m outside the field rectangle. */
  boolean isOutOfBounds(final int index) {
    return gpActive[index]
        && (gpX[index] < -0.25
            || gpX[index] > manifest.fieldLengthMeters() + 0.25
            || gpY[index] < -0.25
            || gpY[index] > manifest.fieldWidthMeters() + 0.25);
  }

  List<AdvantageScopePoseBridge.TelemetryPose> projectilePosesBlueOrigin() {
    return projectiles.stream()
        .map(ProjectileAerodynamicsModel.ProjectileFlightState::positionMeters)
        .map(at -> new AdvantageScopePoseBridge.TelemetryPose(at.x(), at.y(), at.z(), 1, 0, 0, 0))
        .toList();
  }

  /** Converts a Blue-origin pose. */
  AdvantageScopePoseBridge.TelemetryPose fromBlueOrigin(
      final AdvantageScopePoseBridge.TelemetryPose bluePose, final FieldOrigin origin) {
    return switch (origin) {
      case BLUE -> bluePose;
      case CENTER -> poseBridge.toCenterOrigin(bluePose);
      case CENTER_RED -> poseBridge.toCenterRed(bluePose);
    };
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
