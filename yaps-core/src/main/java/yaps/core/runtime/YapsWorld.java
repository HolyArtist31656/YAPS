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
  private static final double GEAR_RATIO = 6.75;
  private static final double WHEEL_RADIUS_METERS = 0.0508;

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
  private double robotWzRps;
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
  private boolean closed;

  private YapsWorld(
      final RobotSimulationConfig config,
      final SeasonFieldProvider fieldProvider,
      final @Nullable NativePhysicsBridge nativeBridge) {
    this.config = config;
    this.fieldProvider = fieldProvider;
    this.nativeBridge = nativeBridge;
    this.scheduler = new SubstepSimulationScheduler();
    this.canBus =
        new DeterministicCanBus(config.vendorProfile().defaultCanBus(), config.deterministicSeed());
    this.battery =
        new LeadAcidBatteryModel(0.015, 0.008, 2.5, 0.012, 45.0, 1.0, AMBIENT_TEMP_CELSIUS);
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
      robotWzRps = 0.0;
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
    Objects.requireNonNull(config, "config must not be null");
    Objects.requireNonNull(nativeLibraryPath, "nativeLibraryPath must not be null");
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
      bridge.loadMjcf(buildRobotArenaMjcf(config.chassisMassKilograms(), provider.manifest()));
      return new YapsWorld(config, provider, bridge);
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
    Objects.requireNonNull(config, "config must not be null");
    SeasonFieldProvider provider = resolveFieldProvider(config.seasonFieldIdentifier());
    return new YapsWorld(config, provider, null);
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

  private void stepInnerSubstep(final double simTimeSeconds) {
    double totalSupplyCurrent = 6.0;
    double[] moduleForcesNewtons = new double[4];
    double peakTemp = AMBIENT_TEMP_CELSIUS;

    double brownoutCutoff = config.brownoutVoltageVolts();
    double brownoutScale =
        lastBusVoltageVolts <= brownoutCutoff
            ? 0.0
            : (lastBusVoltageVolts < brownoutCutoff + 1.0
                ? (lastBusVoltageVolts - brownoutCutoff)
                : 1.0);
    if (holonomicMode) {
      double targetSpeed = Math.hypot(targetVxWorldMps, targetVyWorldMps);
      double speedErr = Math.hypot(targetVxWorldMps - robotVxMps, targetVyWorldMps - robotVyMps);
      double equivVolts =
          Math.min(
              12.0,
              (targetSpeed * 2.2) + (speedErr * 1.4) + (Math.abs(targetOmegaRadPerSec) * 0.6));
      for (int i = 0; i < 4; i++) {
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
      double wheelTorqueNm = motorStates[i].shaftTorqueNm() * GEAR_RATIO;
      moduleForcesNewtons[i] = wheelTorqueNm / WHEEL_RADIUS_METERS;
    }

    lastTotalCurrentAmps = totalSupplyCurrent;
    lastPeakMotorTempCelsius = peakTemp;
    lastBusVoltageVolts = battery.step(totalSupplyCurrent, SUBSTEP_SECONDS);

    double maxTraction = 1.15 * config.chassisMassKilograms() * 9.80665;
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
    double accelX;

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
        double scale = fMag > maxTraction ? (maxTraction / fMag) : 1.0;
        fxWorld = rawFx * scale;
        fyWorld = rawFy * scale;
        double maxYawTorque = maxTraction * 0.5 * config.trackWidthMeters();
        double rawTz =
            (140.0 * (targetOmegaRadPerSec - robotWzRps) * brownoutScale) - 8.0 * robotWzRps;
        tzNet = Math.max(-maxYawTorque, Math.min(maxYawTorque, rawTz));
      } else {
        fxWorld = fxBody * cosYaw - 18.0 * robotVxMps;
        fyWorld = fxBody * sinYaw - 18.0 * robotVyMps;
        tzNet = tzWorld - 12.0 * robotWzRps;
      }
      accelX = fxBody / config.chassisMassKilograms();
      nativeBridge.setBodyWrench(0, fxWorld, fyWorld, 0.0, 0.0, 0.0, tzNet);
      nativeBridge.step(SUBSTEP_SECONDS);
      if (nativeBridge.bodyCount() > 0) {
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
        robotWzRps = chassis.angularVelocityZRps();
      }
      double halfTrack = 0.5 * config.trackWidthMeters();
      if (holonomicMode) {
        double chassisSpeedMps = Math.hypot(robotVxMps, robotVyMps);
        double yawTangentialMps = Math.abs(robotWzRps) * halfTrack;
        double holonomicRotorOmega =
            ((chassisSpeedMps + yawTangentialMps) / WHEEL_RADIUS_METERS) * GEAR_RATIO;
        for (int i = 0; i < 4; i++) {
          rotorVelocitiesRadPerSec[i] = holonomicRotorOmega;
        }
      } else {
        double vForwardBody = robotVxMps * cosYaw + robotVyMps * sinYaw;
        double vLeft = vForwardBody - robotWzRps * halfTrack;
        double vRight = vForwardBody + robotWzRps * halfTrack;
        double leftRotorOmega = (vLeft / WHEEL_RADIUS_METERS) * GEAR_RATIO;
        double rightRotorOmega = (vRight / WHEEL_RADIUS_METERS) * GEAR_RATIO;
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
      accelX = (fxBody - dragForce) / config.chassisMassKilograms();
      robotVxMps += accelX * SUBSTEP_SECONDS;
      robotXMeters += robotVxMps * SUBSTEP_SECONDS;
      double wheelOmega = robotVxMps / WHEEL_RADIUS_METERS;
      double rotorOmega = wheelOmega * GEAR_RATIO;
      for (int i = 0; i < 4; i++) {
        rotorVelocitiesRadPerSec[i] = rotorOmega;
        rotorPositionsRad[i] += rotorOmega * SUBSTEP_SECONDS;
      }
      if (nativeBridge != null) {
        nativeBridge.step(SUBSTEP_SECONDS);
      }
    }

    lastImuSample =
        imuModel.sample(
            robotQw,
            robotQx,
            robotQy,
            robotQz,
            accelX,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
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

  private static String buildRobotArenaMjcf(
      final double chassisMassKg, final SeasonFieldManifest manifest) {
    double halfL = 0.5 * manifest.fieldLengthMeters();
    double halfW = 0.5 * manifest.fieldWidthMeters();
    return String.format(
        Locale.ROOT,
        "<mujoco model=\"yaps_world\">"
            + "<option timestep=\"0.001\" gravity=\"0 0 -9.80665\"/>"
            + "<worldbody>"
            + "<geom name=\"carpet\" type=\"plane\" size=\"%.2f %.2f 0.1\""
            + " friction=\"%.2f 0.005 0.0001\"/>"
            + "<geom name=\"wall_blue\" type=\"box\" pos=\"-0.05 %.3f 0.50\" size=\"0.05 %.3f 0.50\"/>"
            + "<geom name=\"wall_red\" type=\"box\" pos=\"%.3f %.3f 0.50\" size=\"0.05 %.3f 0.50\"/>"
            + "<geom name=\"wall_south\" type=\"box\" pos=\"%.3f -0.05 0.50\" size=\"%.3f 0.05 0.50\"/>"
            + "<geom name=\"wall_north\" type=\"box\" pos=\"%.3f %.3f 0.50\" size=\"%.3f 0.05 0.50\"/>"
            + "<body name=\"robot_chassis\" pos=\"2.0 %.3f 0.25\">"
            + "<freejoint/>"
            + "<geom type=\"box\" size=\"0.35 0.35 0.15\" mass=\"%.2f\""
            + " friction=\"0.02 0.001 0.0001\" priority=\"1\"/>"
            + "</body>"
            + "</worldbody>"
            + "</mujoco>",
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
        halfL,
        halfW,
        chassisMassKg);
  }

  private static double requireFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(fieldName + " must be finite");
    }
    return value;
  }
}
