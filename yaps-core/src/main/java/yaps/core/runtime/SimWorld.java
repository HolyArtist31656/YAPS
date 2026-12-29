// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.lang.System.Logger;
import java.lang.System.Logger.Level;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.NoSuchElementException;
import java.util.Objects;
import java.util.Optional;
import java.util.ServiceLoader;
import java.util.stream.IntStream;
import org.jspecify.annotations.Nullable;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.bus.DeterministicCanBus;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryLoader;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.scene.RobotModel;
import yaps.core.telemetry.SimWorldTelemetryProvider;
import yaps.core.telemetry.SimWorldTelemetrySink;
import yaps.spi.SeasonFieldManifest;

/**
 * A simulated field with your robot on it.
 *
 * <pre>{@code
 * SimWorld world =
 *     new SimWorld(
 *         new SimWorldConfig(robotConfig).withTelemetry("YAPS", TelemetryVerbosity.MID));
 *
 * // Every 20 ms, in simulation only:
 * world.setFieldRelativeChassisSpeeds(speeds);
 * world.simIterate();
 * world.updateTelemetry();
 * }</pre>
 *
 * <p>The world loads MuJoCo from the native library of the YAPS vendordep. If it cannot, it logs a
 * warning and runs without collisions. {@link SimWorldConfig#withNativeRequired} turns that into an
 * exception.
 *
 * <p>Poses, velocities and spins on the field use the origin of {@link
 * SimWorldConfig#withFieldOrigin} unless a method takes a {@link FieldOrigin}. By default, this is
 * the origin of WPILib 2027: the center of the field, with X toward the blue wall. Create and use a
 * world on one thread.
 */
@SuppressWarnings("deprecation") // YapsWorld is the engine behind this class.
public final class SimWorld implements AutoCloseable {

  private static final Logger LOGGER = System.getLogger(SimWorld.class.getName());

  private static final String SETUP_HELP =
      "Start the simulation with 'WPILib: Simulate Robot Code' or './gradlew run', which"
          + " unpack the native library of the YAPS vendordep. Outside a robot project, set"
          + " -D"
          + NativeLibraryLoader.LIBRARY_PROPERTY
          + "=<path> or the environment variable "
          + NativeLibraryLoader.LIBRARY_ENV
          + ".";

  /** Twice the grip of the wheel presets is already more than any real carpet gives. */
  private static final double MAX_CARPET_FRICTION_SCALE = 2.0;

  private final YapsWorld engine;

  YapsWorld engine() {
    return engine;
  }

  private final FieldFrame frame;
  private final boolean determinismLocked;
  private final double initialBrownoutVolts;
  private final List<SimRobot> robots;
  private final SimGamePieces gamePieces;
  private final SimFieldParts fieldParts;
  private final List<SimWorldTelemetrySink> telemetrySinks = new ArrayList<>();
  private boolean tunedRun;
  private boolean closed;

  /**
   * Creates a world and copies the config, so later changes to it have no effect here.
   *
   * @param config robot, field and telemetry
   * @throws IllegalStateException if the native library cannot be used although {@link
   *     SimWorldConfig#withNativeRequired} or a custom robot needs it, or if MuJoCo rejects the
   *     custom robot or the field pack
   * @throws RobotSimConfigurationException if two settings contradict each other
   */
  public SimWorld(final SimWorldConfig config) {
    this(
        config,
        Objects.requireNonNull(config, "config must not be null").isHeadless()
            ? null
            : NativeLibraryLoader.resolveLibraryPath().orElse(null));
  }

  /** Creates a world with a given native library, or {@code null} if none was found. */
  SimWorld(final SimWorldConfig config, final @Nullable Path nativeLibrary) {
    requireSinkThatKeepsTheLock(config);
    this.determinismLocked = config.isDeterminismLocked();
    WorldSetup setup = config.toWorldSetup();
    requireFlatCarpetForTank(setup);
    this.frame = setup.fieldFrame(config.getFieldOrigin());
    this.engine = openEngine(config, setup, nativeLibrary);
    this.initialBrownoutVolts = engine.brownoutVoltageVolts();
    try {
      engine.setMechanisms(config.getRobotConfig().getMechanisms());
      config.getRobotConfig().getStepListener().ifPresent(engine::setStepListener);
      this.robots =
          IntStream.range(0, engine.robotCount())
              .mapToObj(i -> new SimRobot(engine, frame, i))
              .toList();
      this.gamePieces = new SimGamePieces(engine, frame, setup.funnels());
      this.fieldParts = new SimFieldParts(engine, frame);
      openNamedTelemetry(config).ifPresent(telemetrySinks::add);
      config.getTelemetrySink().ifPresent(telemetrySinks::add);
    } catch (RuntimeException | Error ex) {
      engine.close();
      throw ex;
    }
  }

  private static void requireSinkThatKeepsTheLock(final SimWorldConfig config) {
    if (config.isDeterminismLocked()
        && config.getTelemetrySink().filter(SimWorldTelemetrySink::isLiveTuning).isPresent()) {
      throw new RobotSimConfigurationException(
          "SimWorldConfig.withDeterminismLock(boolean)",
          "refuses live tuning, because a value changed on a dashboard makes the run impossible to"
              + " repeat. Remove SimWorldTelemetryConfig.withLiveTuning(true) or the lock");
    }
  }

  private static void requireFlatCarpetForTank(final WorldSetup setup) {
    if (setup.tank() != null && !setup.ramps().isEmpty()) {
      throw new RobotSimConfigurationException(
          "TankRobotSimConfig",
          "a tank drive only works on flat carpet yet, but the field has the ramp '"
              + setup.ramps().get(0).name()
              + "'. Use a field without ramps, such as the default one");
    }
  }

  private static YapsWorld openEngine(
      final SimWorldConfig config, final WorldSetup setup, final @Nullable Path nativeLibrary) {
    RobotModel model = config.getRobotConfig().getRobotModel().orElse(null);
    if (model != null) {
      requireWorldForRobotModel(config);
    } else if (!config.getRobotConfig().getMechanisms().isEmpty()) {
      throw new RobotSimConfigurationException(
          "RobotSimConfig.withMechanisms(...)",
          "needs a robot with joints. Add it with withRobotModel(RobotModel)");
    }
    if (config.isHeadless()) {
      if (config.isNativeRequired()) {
        throw new RobotSimConfigurationException(
            "SimWorldConfig.withHeadless(boolean)",
            "contradicts withNativeRequired(true). Remove one of them");
      }
      return YapsWorld.openHeadless(setup);
    }

    String problem = findNativeProblem(nativeLibrary);
    if (nativeLibrary != null && problem == null) {
      return model != null
          ? YapsWorld.openWithRobotModel(nativeLibrary, setup, model)
          : YapsWorld.open(nativeLibrary, setup);
    }
    if (config.isNativeRequired()) {
      throw new IllegalStateException(
          "SimWorldConfig.withNativeRequired(true): " + problem + " " + SETUP_HELP);
    }
    if (model != null) {
      throw new IllegalStateException(
          "RobotSimConfig.withRobotModel(RobotModel) needs MuJoCo: " + problem + " " + SETUP_HELP);
    }
    LOGGER.log(
        Level.WARNING,
        "YAPS runs WITHOUT MuJoCo. "
            + problem
            + " Disabled: collisions with walls, robots and obstacles, tipping, ramps, game piece"
            + " contact and flight, and all robots except robot 0. "
            + SETUP_HELP
            + " To run like this on purpose, use SimWorldConfig.withHeadless(true).");
    return YapsWorld.openHeadless(setup);
  }

  private static void requireWorldForRobotModel(final SimWorldConfig config) {
    String conflict = null;
    String reason = "";
    if (config.isHeadless()) {
      conflict = "SimWorldConfig.withHeadless(true)";
      reason = "MuJoCo has to simulate its bodies and joints";
    } else if (config.getRobotCount() > 1) {
      conflict = "SimWorldConfig.withRobotCount(" + config.getRobotCount() + ")";
      reason = "it has to be the only robot, because all robots of a world share one chassis model";
    }
    if (conflict != null) {
      throw new RobotSimConfigurationException(
          "RobotSimConfig.withRobotModel(RobotModel)",
          "a custom robot does not work together with "
              + conflict
              + " yet: "
              + reason
              + ". Remove one of them");
    }
  }

  /** Returns why a library cannot simulate contact, or null if it can. */
  private static @Nullable String findNativeProblem(final @Nullable Path nativeLibrary) {
    if (nativeLibrary == null) {
      return "The native library " + NativeLibraryLoader.platformLibraryFileName() + " is missing.";
    }
    try (NativePhysicsBridge probe =
        NativePhysicsBridge.open(nativeLibrary, new PhysicsKernelConfig())) {
      return probe.isMujocoEnabled()
          ? null
          : "The native library " + nativeLibrary + " was built without MuJoCo.";
    } catch (IllegalArgumentException | IllegalStateException | NoSuchElementException ex) {
      return "The native library " + nativeLibrary + " does not load (" + ex.getMessage() + ").";
    }
  }

  private static Optional<SimWorldTelemetrySink> openNamedTelemetry(final SimWorldConfig config) {
    if (config.getTelemetryName().isEmpty() || config.getTelemetryVerbosity().isEmpty()) {
      return Optional.empty();
    }
    String name = config.getTelemetryName().get();
    Optional<SimWorldTelemetryProvider> provider =
        ServiceLoader.load(SimWorldTelemetryProvider.class).findFirst();
    if (provider.isEmpty()) {
      LOGGER.log(
          Level.WARNING,
          "SimWorldConfig.withTelemetry(\""
              + name
              + "\", ...) publishes nothing, because yaps-adapters is not installed. Install the"
              + " YAPS vendordep, or use withTelemetrySink(...).");
    }
    return provider.map(
        found ->
            found.create(
                name,
                config.getTelemetryVerbosity().get(),
                config.getFieldOrigin(),
                config.getGamePiecePeriod()));
  }

  /**
   * Advances the simulation by one robot period of 20 ms. Call it once per loop.
   *
   * @throws IllegalStateException if the world is closed, or if the physics became unstable
   */
  public void simIterate() {
    requireOpen();
    engine.advanceRobotPeriod();
  }

  /**
   * Publishes the current state to the telemetry chosen in {@link SimWorldConfig}. Does nothing if
   * there is none.
   *
   * @throws IllegalStateException if the world is closed
   */
  public void updateTelemetry() {
    requireOpen();
    for (SimWorldTelemetrySink sink : telemetrySinks) {
      sink.publish(this);
    }
  }

  /**
   * Returns battery, motor, IMU and contact values in one immutable object.
   *
   * <p>Its poses and projectiles do not follow {@link SimWorldConfig#withFieldOrigin}. Each says
   * which origin it uses.
   *
   * @return current state
   */
  public YapsWorldSnapshot getSnapshot() {
    return engine.snapshot();
  }

  /**
   * Returns where your robot really is, seen from above. Compare it with your odometry.
   *
   * @return pose of robot 0 from the origin of {@link SimWorldConfig#withFieldOrigin}
   */
  public Pose2d getSimPose() {
    return getRobot(0).getSimPose();
  }

  /**
   * Returns where your robot really is, with tilt and height.
   *
   * @return pose of robot 0 from the origin of {@link SimWorldConfig#withFieldOrigin}; {@code z} is
   *     0 when the wheels stand on the carpet
   */
  public Pose3d getSimPose3d() {
    return getRobot(0).getSimPose3d();
  }

  /**
   * Drives your robot at a velocity, as far as its grip and its motors allow. It holds until the
   * next drive call.
   *
   * @param fieldRelativeChassisSpeeds velocity along the axes of the field, which point as {@link
   *     SimWorldConfig#withFieldOrigin} says
   */
  public void setFieldRelativeChassisSpeeds(final ChassisVelocities fieldRelativeChassisSpeeds) {
    getRobot(0).setFieldRelativeChassisSpeeds(fieldRelativeChassisSpeeds);
  }

  /**
   * Moves your robot and keeps its velocity and its height. The robot is set level. Call {@link
   * #stop()} as well to put it down at rest.
   *
   * @param pose new pose from the origin of {@link SimWorldConfig#withFieldOrigin}
   * @throws RobotSimConfigurationException if a custom robot would overlap a part of the field. It
   *     then stays where it is
   */
  public void setSimPose(final Pose2d pose) {
    engine.setRobotPose(
        frame.toBlueX(pose.getX()),
        frame.toBlueY(pose.getY()),
        frame.toBlueYaw(pose.getRotation().getRadians()));
  }

  /**
   * Moves your robot. The robot is set level, so only the yaw of the rotation is used.
   *
   * @param pose new pose from the origin of {@link SimWorldConfig#withFieldOrigin}, with {@code z}
   *     0 for wheels on the carpet
   * @param resetVelocity {@code true} to put the robot down at rest, {@code false} to keep its
   *     velocity
   * @throws RobotSimConfigurationException if a custom robot would overlap a part of the field. It
   *     then stays where it is
   */
  public void setSimPose(final Pose3d pose, final boolean resetVelocity) {
    engine.setRobotPose(
        frame.toBlueX(pose.getX()),
        frame.toBlueY(pose.getY()),
        pose.getZ() + engine.robotOriginHeightMeters(),
        frame.toBlueYaw(pose.getRotation().getZ()),
        resetVelocity);
  }

  /**
   * Sets the velocity of your robot to zero at once, unlike braking.
   *
   * <p>The last drive command stays active. Command zero speed too if the robot should stay put.
   */
  public void stop() {
    engine.stopRobot(0);
  }

  /**
   * Returns the number of robots.
   *
   * @return robot count
   */
  public int getRobotCount() {
    return robots.size();
  }

  /**
   * Returns one robot.
   *
   * @param index 0 for your robot, and up to {@code getRobotCount() - 1} for the others
   * @return robot
   */
  public SimRobot getRobot(final int index) {
    if (index < 0 || index >= robots.size()) {
      throw new IllegalArgumentException(
          "There is no robot "
              + index
              + ". The world has "
              + robots.size()
              + ", set by SimWorldConfig.withRobotCount(int).");
    }
    return robots.get(index);
  }

  /**
   * Returns the poses of all robots.
   *
   * @param origin origin of the returned poses
   * @return one pose per robot, in order; {@code z} is 0 for wheels on the carpet
   */
  public List<Pose3d> getRobotPoses(final FieldOrigin origin) {
    return robots.stream().map(robot -> robot.getSimPose3d(origin)).toList();
  }

  /**
   * Returns the game pieces.
   *
   * @return game pieces of this world
   */
  public SimGamePieces getGamePieces() {
    return gamePieces;
  }

  /**
   * Launches a ball that flies on its own and touches nothing. It disappears at the carpet.
   *
   * <p>Use {@link SimGamePieces#launch} for a real game piece. This one also works in a headless
   * world, and it does not use up a game piece.
   *
   * @param initialState position, velocity and spin at launch, from the origin and along the axes
   *     of {@link SimWorldConfig#withFieldOrigin}
   */
  public void launchProjectile(
      final ProjectileAerodynamicsModel.ProjectileFlightState initialState) {
    engine.launchProjectile(frame.toBlue(initialState));
  }

  /**
   * Returns the poses of the balls from {@link #launchProjectile} that are still in the air.
   *
   * @param origin origin of the returned poses
   * @return ball poses
   */
  public List<Pose3d> getProjectilePoses(final FieldOrigin origin) {
    return engine.projectilePosesBlueOrigin().stream()
        .map(pose -> engine.fromBlueOrigin(pose, origin).toPose3d())
        .toList();
  }

  /**
   * Returns the moving parts that the field pack brought, such as doors or loose game pieces.
   *
   * @return field parts, without any in a headless world
   */
  public SimFieldParts getFieldParts() {
    return fieldParts;
  }

  /**
   * Returns the poses of the walls, funnel panels and nets that bend.
   *
   * @param origin origin of the returned poses
   * @return panel poses, empty in a headless world and on a field where nothing bends
   */
  public List<Pose3d> getFieldPanelPoses(final FieldOrigin origin) {
    return engine.flexingFieldPanelPosesBlueOrigin().stream()
        .map(pose -> engine.fromBlueOrigin(pose, origin).toPose3d())
        .toList();
  }

  /**
   * Returns how far the most bent field wall is pushed out right now.
   *
   * @return wall deflection
   */
  public Distance getMaxPerimeterFlex() {
    return Meters.of(engine.maxPerimeterFlexMeters());
  }

  /**
   * Returns how far the most bent funnel panel or net is turned right now.
   *
   * @return panel deflection
   */
  public Angle getMaxFunnelFlex() {
    return Degrees.of(engine.maxFunnelFlexDegrees());
  }

  /**
   * Returns the battery voltage under the present load.
   *
   * @return battery voltage of robot 0
   */
  public Voltage getBatteryVoltage() {
    return Volts.of(engine.batteryVoltageVolts());
  }

  /**
   * Returns whether the battery voltage is at or below the brownout voltage.
   *
   * @return {@code true} while the drive motors are cut off
   */
  public boolean isBrownedOut() {
    return engine.isBrownedOut();
  }

  /**
   * Returns the battery voltage at which the drive motors are cut off.
   *
   * @return value of the robot config, or the latest one from {@link #setBrownoutVoltage}
   */
  public Voltage getBrownoutVoltage() {
    return Volts.of(engine.brownoutVoltageVolts());
  }

  /**
   * Changes the brownout voltage while the world runs. It counts from the next {@link
   * #simIterate()}.
   *
   * @param voltage brownout voltage, zero or more
   * @throws IllegalArgumentException if the voltage is negative or not finite
   * @throws IllegalStateException if {@link SimWorldConfig#withDeterminismLock} is on
   */
  public void setBrownoutVoltage(final Voltage voltage) {
    requireUnlocked("setBrownoutVoltage(Voltage)");
    double volts = voltage.in(Volts);
    if (!Double.isFinite(volts) || volts < 0.0) {
      throw new IllegalArgumentException(
          "The brownout voltage has to be 0 V or more, but got " + volts + " V");
    }
    tunedRun |= volts != initialBrownoutVolts;
    engine.setBrownoutVoltageVolts(volts);
  }

  /**
   * Returns how much grip the wheels have on the carpet, compared with their preset.
   *
   * @return 1 unless {@link #setCarpetFrictionScale} changed it
   */
  public double getCarpetFrictionScale() {
    return engine.carpetFrictionScale();
  }

  /**
   * Makes the carpet more or less slippery for the wheels of all robots while the world runs. It
   * counts from the next {@link #simIterate()}. Game pieces roll as before.
   *
   * @param scale factor on the friction of the wheels, from 0 for no grip to 2
   * @throws IllegalArgumentException if the scale is outside that range
   * @throws IllegalStateException if {@link SimWorldConfig#withDeterminismLock} is on
   */
  public void setCarpetFrictionScale(final double scale) {
    requireUnlocked("setCarpetFrictionScale(double)");
    if (!(scale >= 0.0 && scale <= MAX_CARPET_FRICTION_SCALE)) {
      throw new IllegalArgumentException(
          "The carpet friction scale has to be from 0 to "
              + MAX_CARPET_FRICTION_SCALE
              + ", but got "
              + scale);
    }
    tunedRun |= scale != 1.0;
    engine.setCarpetFrictionScale(scale);
  }

  /**
   * Returns whether a setting was ever changed away from the config while the world ran. It stays
   * {@code true} when the setting is changed back, because the run cannot be repeated from its
   * config any more.
   *
   * @return {@code true} after {@link #setBrownoutVoltage} or {@link #setCarpetFrictionScale}
   *     changed something
   */
  public boolean isTunedRun() {
    return tunedRun;
  }

  /**
   * Returns the simulated time since the world was created.
   *
   * @return simulated time, 20 ms more after each {@link #simIterate()}
   */
  public Time getSimulationTime() {
    return Seconds.of(engine.simulationTimeSeconds());
  }

  /**
   * Returns the size, carpet and obstacles of the season field.
   *
   * @return description of the field pack
   */
  public SeasonFieldManifest getFieldManifest() {
    return engine.fieldManifest();
  }

  /**
   * Returns the CAN bus model with the timing from {@code RobotSimConfig.withCanBus(...)}.
   *
   * @return CAN bus, which carries only the frames you send through it
   */
  public DeterministicCanBus getCanBus() {
    return engine.canBus();
  }

  /**
   * Returns whether MuJoCo is running, which means that robots and game pieces can collide.
   *
   * @return {@code false} for a headless world
   */
  public boolean isNativePhysicsActive() {
    return engine.isNativePhysicsActive();
  }

  /** Closes the telemetry and releases the native memory. */
  @Override
  public void close() {
    if (closed) {
      return;
    }
    engine.close();
    closed = true;
    telemetrySinks.forEach(SimWorldTelemetrySink::close);
  }

  private void requireUnlocked(final String method) {
    if (determinismLocked) {
      throw new IllegalStateException(
          "SimWorld." + method + " is refused by SimWorldConfig.withDeterminismLock(true)");
    }
  }

  private void requireOpen() {
    if (closed) {
      throw new IllegalStateException("This SimWorld is closed");
    }
  }
}
