// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleUnaryOperator;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Voltage;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel.ProjectileFlightState;
import yaps.core.bus.CanBusProfile;
import yaps.core.bus.SubstepSimulationScheduler;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.LeadAcidBatteryPreset;
import yaps.core.field.FieldOrigin;
import yaps.core.sensors.BodyFrameImuModel;
import yaps.core.sensors.BodyFrameImuModel.ImuSample;
import yaps.core.sensors.BodyFrameImuPreset;
import yaps.spi.HardwareSimulationAdapter;

/**
 * Verifies deterministic fixed-timestep substepping, bit-exact repeatable trajectories from
 * identical initial states and inputs, and clean state reset invariants on the YAPS runtime.
 */
final class YapsSubstepDeterminismTest {

  private static final double SUBSTEP_SECONDS = 0.001;
  private static final double ODOMETRY_PERIOD_SECONDS = 0.004;
  private static final double ROBOT_PERIOD_SECONDS = 0.020;
  private static final int SUBSTEPS_PER_ROBOT_PERIOD = 20;
  private static final int ODOMETRY_TICKS_PER_ROBOT_PERIOD = 5;
  private static final int DRIVE_MODULE_COUNT = 4;
  private static final long DEFAULT_SEED = 4242L;
  private static final long ALTERNATE_SEED = 9999L;

  private static final BodyFrameImuPreset NOISELESS_IMU =
      new BodyFrameImuPreset("noiseless_test_imu", 0.0, 0.0, 0.0, 1000.0);

  private record AdapterPublishSample(
      double simulatedTimeSeconds,
      double rotorPositionRadians,
      double rotorVelocityRadPerSec,
      double busVoltageVolts,
      double statorCurrentAmps) {}

  private record DriveModuleState(
      double rotorPositionRadians, double rotorVelocityRadPerSec, double statorCurrentAmps) {}

  /** Records every 1 kHz command callback and 250 Hz physics publish callback. */
  private static final class RecordingDriveAdapter implements HardwareSimulationAdapter {

    private final String name;
    private final DoubleUnaryOperator voltageSchedule;
    private final List<Double> substepTimestamps = new ArrayList<>();
    private final List<AdapterPublishSample> publishedSamples = new ArrayList<>();
    private final List<ImuSample> substepImuSamples = new ArrayList<>();
    private @Nullable SimWorld observedWorld;

    private RecordingDriveAdapter(final String name, final DoubleUnaryOperator voltageSchedule) {
      this.name = name;
      this.voltageSchedule = voltageSchedule;
    }

    private void attachWorld(final SimWorld world) {
      this.observedWorld = world;
    }

    private void clearImuSamples() {
      substepImuSamples.clear();
    }

    @Override
    public String adapterName() {
      return name;
    }

    @Override
    public double readCommandedOutput(final double simulatedTimeSeconds) {
      substepTimestamps.add(simulatedTimeSeconds);
      if (observedWorld != null) {
        substepImuSamples.add(observedWorld.getSnapshot().imuSample());
      }
      return voltageSchedule.applyAsDouble(simulatedTimeSeconds);
    }

    @Override
    public void publishPhysicsState(
        final double rotorPositionRadians,
        final double rotorVelocityRadPerSec,
        final double busVoltageVolts,
        final double simulatedTimeSeconds) {
      publishPhysicsState(
          rotorPositionRadians, rotorVelocityRadPerSec, busVoltageVolts, 0.0, simulatedTimeSeconds);
    }

    @Override
    public void publishPhysicsState(
        final double rotorPositionRadians,
        final double rotorVelocityRadPerSec,
        final double busVoltageVolts,
        final double statorCurrentAmps,
        final double simulatedTimeSeconds) {
      publishedSamples.add(
          new AdapterPublishSample(
              simulatedTimeSeconds,
              rotorPositionRadians,
              rotorVelocityRadPerSec,
              busVoltageVolts,
              statorCurrentAmps));
    }
  }

  private static RobotSimConfig deterministicRobotConfig(final long seed) {
    return new RobotSimConfig()
        .withMass(Kilograms.of(56.0))
        .withTrackWidth(Meters.of(0.58))
        .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE)
        .withDriveMotor(DCMotor.getKrakenX60Foc(1))
        .withGearing(6.75)
        .withStatorCurrentLimit(Amps.of(80.0))
        .withSupplyCurrentLimit(Amps.of(55.0))
        .withBattery(LeadAcidBatteryPreset.COMPETITION)
        .withImu(BodyFrameImuPreset.PIGEON_TWO)
        .withCanBus(CanBusProfile.CAN_FD_SYSTEMCORE)
        .withSeed(seed);
  }

  private static SimWorldConfig headlessWorldConfig(final RobotSimConfig robotConfig) {
    return new SimWorldConfig(robotConfig)
        .withHeadless(true)
        .withDeterminismLock(true)
        .withFieldOrigin(FieldOrigin.BLUE);
  }

  private static List<DriveModuleState> captureModuleStates(final SimRobot robot) {
    List<DriveModuleState> states = new ArrayList<>(DRIVE_MODULE_COUNT);
    for (int module = 0; module < DRIVE_MODULE_COUNT; module++) {
      states.add(
          new DriveModuleState(
              robot.getDriveRotorPosition(module).in(Radians),
              robot.getDriveRotorVelocity(module).in(RadiansPerSecond),
              robot.getDriveStatorCurrent(module).in(Amps)));
    }
    return states;
  }

  private static ChassisVelocities velocityCommandForPeriod(final int period) {
    if (period < 30) {
      return new ChassisVelocities(3.2, 1.4, 1.8);
    }
    if (period < 55) {
      return new ChassisVelocities(-2.5, -1.0, -1.2);
    }
    return new ChassisVelocities(0.0, 0.0, 0.0);
  }

  private static ProjectileFlightState sampleProjectile() {
    return new ProjectileFlightState(
        new AerodynamicVector(3.0, 4.0, 0.85),
        new AerodynamicVector(10.5, 1.2, 7.5),
        new AerodynamicVector(0.0, -65.0, 12.0));
  }

  @Test
  void fixedTimestepSteppingAdvancesExactOneKilohertzAndTwoFiftyHertzCadence() {
    RecordingDriveAdapter[] adapters = {
      new RecordingDriveAdapter("fl-observer", time -> 0.0),
      new RecordingDriveAdapter("fr-observer", time -> 0.0),
      new RecordingDriveAdapter("bl-observer", time -> 0.0),
      new RecordingDriveAdapter("br-observer", time -> 0.0)
    };
    RobotSimConfig robotConfig =
        deterministicRobotConfig(DEFAULT_SEED)
            .withDriveAdapters(adapters[0], adapters[1], adapters[2], adapters[3]);

    int totalPeriods = 25;
    try (SimWorld world = new SimWorld(headlessWorldConfig(robotConfig))) {
      assertEquals(0.0, world.getSimulationTime().in(Seconds), 0.0);
      assertEquals(0.0, world.getSnapshot().simulatedTimeSeconds(), 0.0);

      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(2.0, 0.5, 0.3));
      for (int period = 1; period <= totalPeriods; period++) {
        world.simIterate();
        double expectedSeconds = period * ROBOT_PERIOD_SECONDS;
        assertEquals(expectedSeconds, world.getSimulationTime().in(Seconds), 1.0e-12);
        assertEquals(
            world.getSimulationTime().in(Seconds), world.getSnapshot().simulatedTimeSeconds(), 0.0);

        for (RecordingDriveAdapter adapter : adapters) {
          assertEquals(period * SUBSTEPS_PER_ROBOT_PERIOD, adapter.substepTimestamps.size());
          assertEquals(period * ODOMETRY_TICKS_PER_ROBOT_PERIOD, adapter.publishedSamples.size());
        }
      }
    }

    RecordingDriveAdapter frontLeft = adapters[0];
    for (int step = 0; step < frontLeft.substepTimestamps.size(); step++) {
      double expectedSubstepTime = (step + 1) * SUBSTEP_SECONDS;
      assertEquals(expectedSubstepTime, frontLeft.substepTimestamps.get(step), 1.0e-12);
      if (step > 0) {
        double delta =
            frontLeft.substepTimestamps.get(step) - frontLeft.substepTimestamps.get(step - 1);
        assertEquals(SUBSTEP_SECONDS, delta, 1.0e-12);
      }
    }
    for (int tick = 0; tick < frontLeft.publishedSamples.size(); tick++) {
      double expectedOdometryTime = (tick + 1) * ODOMETRY_PERIOD_SECONDS;
      assertEquals(
          expectedOdometryTime, frontLeft.publishedSamples.get(tick).simulatedTimeSeconds(), 1e-12);
      if (tick > 0) {
        double delta =
            frontLeft.publishedSamples.get(tick).simulatedTimeSeconds()
                - frontLeft.publishedSamples.get(tick - 1).simulatedTimeSeconds();
        assertEquals(ODOMETRY_PERIOD_SECONDS, delta, 1.0e-12);
      }
    }

    // Verify SubstepSimulationScheduler directly for both default and custom fixed timesteps.
    SubstepSimulationScheduler customScheduler = new SubstepSimulationScheduler(0.002, 2, 10);
    List<Double> physicsTimes = new ArrayList<>();
    List<Double> odometryTimes = new ArrayList<>();
    List<Double> robotTimes = new ArrayList<>();
    for (int period = 0; period < 1000; period++) {
      customScheduler.stepRobotPeriod(physicsTimes::add, odometryTimes::add, robotTimes::add);
    }
    assertEquals(10_000L, customScheduler.totalSubsteps());
    assertEquals(5_000L, customScheduler.totalOdometryTicks());
    assertEquals(1_000L, customScheduler.totalRobotTicks());
    assertEquals(20.0, customScheduler.simulatedTimeSeconds(), 0.0);
    assertEquals(10_000, physicsTimes.size());
    assertEquals(5_000, odometryTimes.size());
    assertEquals(1_000, robotTimes.size());
    assertEquals(20.0, physicsTimes.getLast(), 0.0);
    assertEquals(20.0, odometryTimes.getLast(), 0.0);
    assertEquals(20.0, robotTimes.getLast(), 0.0);

    assertThrows(IllegalArgumentException.class, () -> new SubstepSimulationScheduler(0.0, 4, 20));
    assertThrows(
        IllegalArgumentException.class, () -> new SubstepSimulationScheduler(Double.NaN, 4, 20));
    assertThrows(
        IllegalArgumentException.class, () -> new SubstepSimulationScheduler(0.001, 0, 20));
    assertThrows(IllegalArgumentException.class, () -> new SubstepSimulationScheduler(0.001, 4, 0));
  }

  @Test
  void fixedTimestepSteppingIsIndependentOfWallClockPacing() throws InterruptedException {
    Pose3d initialPose = new Pose3d(4.0, 3.0, 0.0, new Rotation3d(0.0, 0.0, 0.4));
    List<YapsWorldSnapshot> continuousRun = new ArrayList<>();
    List<YapsWorldSnapshot> pacedRun = new ArrayList<>();

    try (SimWorld continuous =
            new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)));
        SimWorld paced =
            new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)))) {
      continuous.setSimPose(initialPose, true);
      paced.setSimPose(initialPose, true);
      continuous.launchProjectile(sampleProjectile());
      paced.launchProjectile(sampleProjectile());

      for (int period = 0; period < 30; period++) {
        ChassisVelocities command = velocityCommandForPeriod(period);
        continuous.setFieldRelativeChassisSpeeds(command);
        continuous.simIterate();
        continuousRun.add(continuous.getSnapshot());
      }

      for (int period = 0; period < 30; period++) {
        if (period == 10 || period == 20) {
          Thread.sleep(5L);
        }
        ChassisVelocities command = velocityCommandForPeriod(period);
        paced.setFieldRelativeChassisSpeeds(command);
        paced.simIterate();
        pacedRun.add(paced.getSnapshot());
      }
    }

    assertEquals(continuousRun, pacedRun);
  }

  @Test
  void identicalInitialStatesAndVelocityInputsProduceBitExactRepeatableTrajectories() {
    Pose3d startPose = new Pose3d(2.5, 3.5, 0.0, new Rotation3d(0.0, 0.0, 0.35));
    int totalPeriods = 80;

    try (SimWorld worldA =
            new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)));
        SimWorld worldB =
            new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)));
        SimWorld differentSeed =
            new SimWorld(headlessWorldConfig(deterministicRobotConfig(ALTERNATE_SEED)))) {
      worldA.setSimPose(startPose, true);
      worldB.setSimPose(startPose, true);
      differentSeed.setSimPose(startPose, true);
      worldA.launchProjectile(sampleProjectile());
      worldB.launchProjectile(sampleProjectile());
      differentSeed.launchProjectile(sampleProjectile());

      boolean sawImuSeedDivergence = false;
      boolean sawActiveProjectileFlight = false;
      double minBatteryVolts = Double.POSITIVE_INFINITY;
      double maxWindingTempCelsius = Double.NEGATIVE_INFINITY;

      for (int period = 0; period < totalPeriods; period++) {
        ChassisVelocities command = velocityCommandForPeriod(period);
        worldA.setFieldRelativeChassisSpeeds(command);
        worldB.setFieldRelativeChassisSpeeds(command);
        differentSeed.setFieldRelativeChassisSpeeds(command);

        worldA.simIterate();
        worldB.simIterate();
        differentSeed.simIterate();

        YapsWorldSnapshot snapA = worldA.getSnapshot();
        YapsWorldSnapshot snapB = worldB.getSnapshot();
        YapsWorldSnapshot snapDifferent = differentSeed.getSnapshot();

        assertEquals(snapA, snapB, "Mismatch at period " + period);
        assertEquals(worldA.getSimPose3d(), worldB.getSimPose3d(), "Pose mismatch at " + period);
        assertEquals(
            captureModuleStates(worldA.getRobot(0)),
            captureModuleStates(worldB.getRobot(0)),
            "Module mismatch at period " + period);

        sawImuSeedDivergence |= !snapA.imuSample().equals(snapDifferent.imuSample());
        sawActiveProjectileFlight |= !snapA.activeProjectiles().isEmpty();
        minBatteryVolts = Math.min(minBatteryVolts, snapA.batteryVoltageVolts());
        maxWindingTempCelsius =
            Math.max(maxWindingTempCelsius, snapA.peakMotorWindingTempCelsius());
      }

      Pose3d endPose = worldA.getSimPose3d();
      assertTrue(
          endPose.getTranslation().getDistance(startPose.getTranslation()) > 0.3,
          "Robot should travel meaningfully, end=" + endPose);
      assertTrue(
          Math.abs(endPose.getRotation().getZ() - startPose.getRotation().getZ()) > 0.1,
          "Robot should rotate meaningfully, end=" + endPose);
      assertTrue(minBatteryVolts < 12.5, "Battery should sag under load: " + minBatteryVolts);
      assertTrue(maxWindingTempCelsius > 22.0, "Motors should heat: " + maxWindingTempCelsius);
      assertTrue(sawActiveProjectileFlight, "Projectile should fly during trajectory");
      assertTrue(sawImuSeedDivergence, "Different seeds should produce distinct IMU noise streams");
    }
  }

  @Test
  void identicalOpenLoopModuleInputsAndAdaptersProduceBitExactRepeatableTrajectories() {
    Pose3d startPose = new Pose3d(4.0, 2.5, 0.0, new Rotation3d(0.0, 0.0, -0.2));

    // Path 1: direct SimRobot.setModuleInputs with asymmetric voltages and changing steer angles.
    try (SimWorld worldA =
            new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)));
        SimWorld worldB =
            new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)))) {
      worldA.setSimPose(startPose, true);
      worldB.setSimPose(startPose, true);

      for (int period = 0; period < 40; period++) {
        Voltage leftVolts = Volts.of(period < 20 ? 5.0 : -3.0);
        Voltage rightVolts = Volts.of(period < 20 ? 7.5 : -1.5);
        Rotation2d frontAngle = Rotation2d.fromRadians(0.25 * Math.sin(period * 0.15));
        Rotation2d rearAngle = Rotation2d.fromRadians(-0.15 * Math.sin(period * 0.15));

        worldA
            .getRobot(0)
            .setModuleInputs(
                leftVolts,
                rightVolts,
                leftVolts,
                rightVolts,
                frontAngle,
                frontAngle,
                rearAngle,
                rearAngle);
        worldB
            .getRobot(0)
            .setModuleInputs(
                leftVolts,
                rightVolts,
                leftVolts,
                rightVolts,
                frontAngle,
                frontAngle,
                rearAngle,
                rearAngle);

        worldA.simIterate();
        worldB.simIterate();

        assertEquals(worldA.getSnapshot(), worldB.getSnapshot());
        assertEquals(
            captureModuleStates(worldA.getRobot(0)), captureModuleStates(worldB.getRobot(0)));
      }

      assertTrue(
          worldA.getSimPose3d().getTranslation().getDistance(startPose.getTranslation()) > 0.25);
      assertNotEquals(
          startPose.getRotation().getZ(), worldA.getSimPose3d().getRotation().getZ(), 0.05);
    }

    // Path 2: HardwareSimulationAdapter 1 kHz command callbacks + 250 Hz physics state publishes.
    RecordingDriveAdapter[] adaptersA = createTimeVaryingDriveAdapters();
    RecordingDriveAdapter[] adaptersB = createTimeVaryingDriveAdapters();
    RobotSimConfig configA =
        deterministicRobotConfig(DEFAULT_SEED)
            .withDriveAdapters(adaptersA[0], adaptersA[1], adaptersA[2], adaptersA[3]);
    RobotSimConfig configB =
        deterministicRobotConfig(DEFAULT_SEED)
            .withDriveAdapters(adaptersB[0], adaptersB[1], adaptersB[2], adaptersB[3]);

    try (SimWorld worldA = new SimWorld(headlessWorldConfig(configA));
        SimWorld worldB = new SimWorld(headlessWorldConfig(configB))) {
      worldA.setSimPose(startPose, true);
      worldB.setSimPose(startPose, true);

      for (int period = 0; period < 35; period++) {
        Rotation2d steer = Rotation2d.fromDegrees(period < 18 ? 15.0 : -20.0);
        worldA.getRobot(0).setModuleAngles(steer, steer, steer, steer);
        worldB.getRobot(0).setModuleAngles(steer, steer, steer, steer);

        worldA.simIterate();
        worldB.simIterate();

        assertEquals(worldA.getSnapshot(), worldB.getSnapshot());
      }
    }

    for (int module = 0; module < DRIVE_MODULE_COUNT; module++) {
      assertEquals(adaptersA[module].substepTimestamps, adaptersB[module].substepTimestamps);
      assertEquals(adaptersA[module].publishedSamples, adaptersB[module].publishedSamples);
      assertEquals(35 * ODOMETRY_TICKS_PER_ROBOT_PERIOD, adaptersA[module].publishedSamples.size());
    }
  }

  private static RecordingDriveAdapter[] createTimeVaryingDriveAdapters() {
    return new RecordingDriveAdapter[] {
      new RecordingDriveAdapter("fl", time -> time < 0.35 ? 4.5 : -2.0),
      new RecordingDriveAdapter("fr", time -> time < 0.35 ? 6.5 : -2.0),
      new RecordingDriveAdapter("bl", time -> time < 0.35 ? 4.5 : -2.0),
      new RecordingDriveAdapter("br", time -> time < 0.35 ? 6.5 : -2.0)
    };
  }

  @Test
  void mutatingConfigAfterWorldCreationDoesNotPerturbTrajectory() {
    RobotSimConfig mutableRobot = deterministicRobotConfig(DEFAULT_SEED);
    SimWorldConfig mutableWorld = headlessWorldConfig(mutableRobot);

    try (SimWorld fromMutated = new SimWorld(mutableWorld);
        SimWorld reference =
            new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)))) {
      // Mutate both config objects aggressively after SimWorld construction.
      mutableRobot
          .withMass(Kilograms.of(85.0))
          .withGearing(12.0)
          .withStatorCurrentLimit(Amps.of(20.0))
          .withSeed(ALTERNATE_SEED);
      mutableWorld
          .withDeterminismLock(false)
          .withFieldOrigin(FieldOrigin.CENTER_RED)
          .withRobotCount(3);

      for (int period = 0; period < 30; period++) {
        ChassisVelocities command = velocityCommandForPeriod(period);
        fromMutated.setFieldRelativeChassisSpeeds(command);
        reference.setFieldRelativeChassisSpeeds(command);
        fromMutated.simIterate();
        reference.simIterate();
        assertEquals(reference.getSnapshot(), fromMutated.getSnapshot());
        assertEquals(reference.getSimPose3d(), fromMutated.getSimPose3d());
      }
    }
  }

  @Test
  void poseResetWithZeroVelocityClearsMotionAndSuppressesImuTeleportSpike() {
    RecordingDriveAdapter[] observers = {
      new RecordingDriveAdapter("fl-imu-watch", time -> 0.0),
      new RecordingDriveAdapter("fr-imu-watch", time -> 0.0),
      new RecordingDriveAdapter("bl-imu-watch", time -> 0.0),
      new RecordingDriveAdapter("br-imu-watch", time -> 0.0)
    };
    RobotSimConfig robotConfig =
        deterministicRobotConfig(DEFAULT_SEED)
            .withImu(NOISELESS_IMU)
            .withDriveAdapters(observers[0], observers[1], observers[2], observers[3]);

    Pose3d resetPose = new Pose3d(6.25, 4.75, 0.0, new Rotation3d(0.0, 0.0, 1.15));

    try (SimWorld world = new SimWorld(headlessWorldConfig(robotConfig))) {
      observers[0].attachWorld(world);

      // Drive hard to build substantial linear/angular velocity, rotor speed, and stator current.
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(3.8, -1.6, 2.2));
      for (int period = 0; period < 40; period++) {
        world.simIterate();
      }
      SimRobot robot = world.getRobot(0);
      double peakRotorSpeedBeforeReset = 0.0;
      double peakCurrentBeforeReset = 0.0;
      for (int module = 0; module < DRIVE_MODULE_COUNT; module++) {
        peakRotorSpeedBeforeReset =
            Math.max(
                peakRotorSpeedBeforeReset,
                Math.abs(robot.getDriveRotorVelocity(module).in(RadiansPerSecond)));
        peakCurrentBeforeReset =
            Math.max(
                peakCurrentBeforeReset, Math.abs(robot.getDriveStatorCurrent(module).in(Amps)));
      }
      assertTrue(peakRotorSpeedBeforeReset > 50.0, "Expected high rotor speed before reset");
      assertTrue(peakCurrentBeforeReset > 1.0, "Expected non-zero stator current before reset");

      // Teleport with resetVelocity = true and command zero speed.
      world.setSimPose(resetPose, true);
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities());

      assertEquals(
          0.0,
          world.getSimPose3d().getTranslation().getDistance(resetPose.getTranslation()),
          1e-12);
      assertEquals(
          resetPose.getRotation().getZ(), world.getSimPose3d().getRotation().getZ(), 1e-12);
      assertEquals(0.0, world.getSimPose3d().getRotation().getX(), 1e-12);
      assertEquals(0.0, world.getSimPose3d().getRotation().getY(), 1e-12);
      for (int module = 0; module < DRIVE_MODULE_COUNT; module++) {
        assertEquals(0.0, robot.getDriveRotorVelocity(module).in(RadiansPerSecond), 0.0);
        assertEquals(0.0, robot.getDriveStatorCurrent(module).in(Amps), 0.0);
      }

      // Inspect every 1 kHz substep after reset, including substep #1 immediately after teleport.
      observers[0].clearImuSamples();
      for (int period = 0; period < 15; period++) {
        world.simIterate();
      }

      assertEquals(15 * SUBSTEPS_PER_ROBOT_PERIOD, observers[0].substepImuSamples.size());
      for (int step = 0; step < observers[0].substepImuSamples.size(); step++) {
        ImuSample sample = observers[0].substepImuSamples.get(step);
        assertEquals(0.0, sample.accelXMpsSq(), 1.0e-9, "accelX spike at substep " + step);
        assertEquals(0.0, sample.accelYMpsSq(), 1.0e-9, "accelY spike at substep " + step);
        assertEquals(
            BodyFrameImuModel.STANDARD_GRAVITY_MPS2,
            sample.accelZMpsSq(),
            1.0e-9,
            "accelZ mismatch at substep " + step);
        assertEquals(0.0, sample.gyroXRadPerSec(), 1.0e-9, "gyroX spike at substep " + step);
        assertEquals(0.0, sample.gyroYRadPerSec(), 1.0e-9, "gyroY spike at substep " + step);
        assertEquals(0.0, sample.gyroZRadPerSec(), 1.0e-9, "gyroZ spike at substep " + step);
      }

      Pose3d settledPose = world.getSimPose3d();
      assertEquals(
          0.0, settledPose.getTranslation().getDistance(resetPose.getTranslation()), 1.0e-9);
      assertEquals(resetPose.getRotation().getZ(), settledPose.getRotation().getZ(), 1.0e-9);
    }
  }

  @Test
  void stopHaltsMotionAtCurrentPoseWhilePoseSyncWithoutResetPreservesMomentum() {
    RecordingDriveAdapter[] observers = {
      new RecordingDriveAdapter("fl-stop-watch", time -> 0.0),
      new RecordingDriveAdapter("fr-stop-watch", time -> 0.0),
      new RecordingDriveAdapter("bl-stop-watch", time -> 0.0),
      new RecordingDriveAdapter("br-stop-watch", time -> 0.0)
    };
    RobotSimConfig robotConfig =
        deterministicRobotConfig(DEFAULT_SEED)
            .withImu(NOISELESS_IMU)
            .withDriveAdapters(observers[0], observers[1], observers[2], observers[3]);

    try (SimWorld world = new SimWorld(headlessWorldConfig(robotConfig))) {
      observers[0].attachWorld(world);
      SimRobot robot = world.getRobot(0);

      // Accelerate to cruising speed along +X in Blue origin.
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(3.5, 0.0, 0.0));
      for (int period = 0; period < 40; period++) {
        world.simIterate();
      }

      // Sync 2D pose without zeroing velocity and switch to zero-voltage coasting.
      Pose2d resyncedPose = new Pose2d(5.0, 3.0, Rotation2d.ZERO);
      world.setSimPose(resyncedPose);
      robot.setModuleInputs(
          Volts.zero(),
          Volts.zero(),
          Volts.zero(),
          Volts.zero(),
          Rotation2d.ZERO,
          Rotation2d.ZERO,
          Rotation2d.ZERO,
          Rotation2d.ZERO);
      world.simIterate();
      assertTrue(
          world.getSimPose().getX() > resyncedPose.getX() + 0.02,
          "setSimPose(Pose2d) must preserve momentum when coasting, x="
              + world.getSimPose().getX());

      // Now stop in place: pose must stay unchanged while velocity, rotor speed, and current clear.
      Pose3d poseAtStop = world.getSimPose3d();
      world.stop();
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities());

      assertEquals(
          0.0,
          world.getSimPose3d().getTranslation().getDistance(poseAtStop.getTranslation()),
          1e-12);
      for (int module = 0; module < DRIVE_MODULE_COUNT; module++) {
        assertEquals(0.0, robot.getDriveRotorVelocity(module).in(RadiansPerSecond), 0.0);
        assertEquals(0.0, robot.getDriveStatorCurrent(module).in(Amps), 0.0);
      }

      observers[0].clearImuSamples();
      for (int period = 0; period < 10; period++) {
        world.simIterate();
      }

      assertEquals(
          0.0,
          world.getSimPose3d().getTranslation().getDistance(poseAtStop.getTranslation()),
          1e-9);
      for (ImuSample sample : observers[0].substepImuSamples) {
        assertEquals(0.0, sample.accelXMpsSq(), 1.0e-9);
        assertEquals(0.0, sample.accelYMpsSq(), 1.0e-9);
        assertEquals(BodyFrameImuModel.STANDARD_GRAVITY_MPS2, sample.accelZMpsSq(), 1.0e-9);
      }
    }
  }

  @Test
  void gamePieceParkingAndRelaunchResetSlotStateCleanly() {
    SimWorldConfig configA =
        headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)).withGamePieceCount(3);
    SimWorldConfig configB =
        headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)).withGamePieceCount(3);

    try (SimWorld worldA = new SimWorld(configA);
        SimWorld worldB = new SimWorld(configB)) {
      SimGamePieces piecesA = worldA.getGamePieces();
      SimGamePieces piecesB = worldB.getGamePieces();

      Translation3d slotZeroPos = new Translation3d(2.0, 2.0, 0.5);
      Translation3d slotOneInitialPos = new Translation3d(9.0, 6.0, 1.2);
      Translation3d slotTwoPos = new Translation3d(4.0, 3.0, 0.5);
      Translation3d relaunchPos = new Translation3d(3.25, 1.75, 0.8);
      Translation3d launchVel = new Translation3d(5.0, 0.0, 2.0);

      piecesA.place(1, slotOneInitialPos);
      piecesB.place(1, slotOneInitialPos);
      assertEquals(0, piecesA.launch(slotZeroPos, launchVel));
      assertEquals(0, piecesB.launch(slotZeroPos, launchVel));
      assertEquals(2, piecesA.launch(slotTwoPos, launchVel));
      assertEquals(2, piecesB.launch(slotTwoPos, launchVel));
      assertEquals(-1, piecesA.launch(relaunchPos, launchVel));
      assertEquals(3, piecesA.getPoses(FieldOrigin.BLUE).size());

      // Park slot 1 and verify clean deactivation and deterministic reuse upon relaunch.
      piecesA.park(1);
      piecesB.park(1);
      assertFalse(piecesA.isActive(1));
      assertEquals(2, piecesA.getPoses(FieldOrigin.BLUE).size());

      assertEquals(1, piecesA.launch(relaunchPos, launchVel));
      assertEquals(1, piecesB.launch(relaunchPos, launchVel));
      assertTrue(piecesA.isActive(1));

      List<Pose3d> posesA = piecesA.getPoses(FieldOrigin.BLUE);
      List<Pose3d> posesB = piecesB.getPoses(FieldOrigin.BLUE);
      assertEquals(3, posesA.size());
      assertEquals(posesA, posesB);
      assertEquals(relaunchPos, posesA.get(1).getTranslation());
    }
  }

  @Test
  void freshWorldAfterDirtyClosedRunMatchesCleanReferenceBitForBit() {
    Pose3d startPose = new Pose3d(3.0, 4.0, 0.0, new Rotation3d(0.0, 0.0, 0.25));
    List<YapsWorldSnapshot> referenceSnapshots = new ArrayList<>();

    try (SimWorld reference =
        new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)))) {
      reference.setSimPose(startPose, true);
      reference.launchProjectile(sampleProjectile());
      for (int period = 0; period < 40; period++) {
        reference.setFieldRelativeChassisSpeeds(velocityCommandForPeriod(period));
        reference.simIterate();
        referenceSnapshots.add(reference.getSnapshot());
      }
    }

    // Exercise an unlocked dirty world with aggressive tuning, CAN traffic, and maneuvers, then
    // close.
    SimWorldConfig dirtyConfig =
        new SimWorldConfig(deterministicRobotConfig(ALTERNATE_SEED))
            .withHeadless(true)
            .withFieldOrigin(FieldOrigin.BLUE);
    try (SimWorld dirty = new SimWorld(dirtyConfig)) {
      dirty.setCarpetFrictionScale(0.35);
      dirty.setBrownoutVoltage(Volts.of(10.5));
      dirty.getCanBus().transmit(1, 2, 12.0, 0.01);
      dirty.launchProjectile(sampleProjectile());
      dirty.setFieldRelativeChassisSpeeds(new ChassisVelocities(-4.0, 3.0, -3.0));
      for (int period = 0; period < 50; period++) {
        dirty.simIterate();
      }
      assertTrue(dirty.isTunedRun());
    }

    // Create a brand-new world from the clean config and verify clean initial invariants +
    // bit-exact replay.
    try (SimWorld fresh =
        new SimWorld(headlessWorldConfig(deterministicRobotConfig(DEFAULT_SEED)))) {
      assertEquals(0.0, fresh.getSimulationTime().in(Seconds), 0.0);
      assertFalse(fresh.isTunedRun());
      assertEquals(1.0, fresh.getCarpetFrictionScale(), 0.0);
      SimRobot robot = fresh.getRobot(0);
      for (int module = 0; module < DRIVE_MODULE_COUNT; module++) {
        assertEquals(0.0, robot.getDriveRotorPosition(module).in(Radians), 0.0);
        assertEquals(0.0, robot.getDriveRotorVelocity(module).in(RadiansPerSecond), 0.0);
        assertEquals(0.0, robot.getDriveStatorCurrent(module).in(Amps), 0.0);
      }

      fresh.setSimPose(startPose, true);
      fresh.launchProjectile(sampleProjectile());
      for (int period = 0; period < 40; period++) {
        fresh.setFieldRelativeChassisSpeeds(velocityCommandForPeriod(period));
        fresh.simIterate();
        assertEquals(
            referenceSnapshots.get(period),
            fresh.getSnapshot(),
            "State leaked into fresh world at period " + period);
      }
    }
  }
}
