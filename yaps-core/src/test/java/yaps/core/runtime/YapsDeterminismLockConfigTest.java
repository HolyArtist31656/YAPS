// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Volts;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.bus.CanBusProfile;
import yaps.core.config.RobotSimConfig;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.config.SwerveRobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.electrical.LeadAcidBatteryPreset;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.AllianceColor;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.field.StandardArenaFieldProvider;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.nativebridge.RigidBodySnapshot;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.scene.ArticulatedMechanismMjcfBuilder;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.MjcfSceneBuilder;
import yaps.core.scene.RobotModel;
import yaps.core.scene.SurfaceMaterial;
import yaps.core.sensors.AdvantageScopePoseBridge;
import yaps.core.sensors.BodyFrameImuModel;
import yaps.core.sensors.BodyFrameImuPreset;
import yaps.core.telemetry.SimWorldTelemetrySink;
import yaps.core.telemetry.TelemetryVerbosity;
import yaps.spi.HardwareSimulationAdapter;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldProvider;

/**
 * Verifies defensive-copy, immutability, and determinism-lock invariants across YAPS configuration
 * builders and simulation telemetry snapshots so caller mutations after world creation cannot
 * corrupt deterministic replay state.
 */
@SuppressWarnings("deprecation") // Exercises both current and legacy builders and world factories.
final class YapsDeterminismLockConfigTest {

  private static final int REPLAY_PERIODS = 60;

  private static HardwareSimulationAdapter passiveAdapter(final String name) {
    return new HardwareSimulationAdapter() {
      @Override
      public String adapterName() {
        return name;
      }

      @Override
      public double readCommandedOutput(final double simulatedTimeSeconds) {
        return 0.0;
      }

      @Override
      public void publishPhysicsState(
          final double rotorPositionRadians,
          final double rotorVelocityRadPerSec,
          final double busVoltageVolts,
          final double simulatedTimeSeconds) {}
    };
  }

  private static ChassisVelocities profileCommandAt(final int period) {
    return new ChassisVelocities(
        3.2 * StrictMath.sin(0.09 * period),
        1.8 * StrictMath.cos(0.07 * period),
        period < (REPLAY_PERIODS / 2) ? 1.5 : -2.1);
  }

  private static ProjectileAerodynamicsModel.ProjectileFlightState sampleShot(final double x) {
    return new ProjectileAerodynamicsModel.ProjectileFlightState(
        new AerodynamicVector(x, 3.0, 1.1),
        new AerodynamicVector(9.5, 0.5, 5.0),
        new AerodynamicVector(0.0, -55.0, 0.0));
  }

  @Test
  void telemetrySnapshotDefensivelyCopiesListsAndPoseArrays() {
    BodyFrameImuModel.ImuSample imu =
        new BodyFrameImuModel.ImuSample(0.1, -0.2, 9.81, 0.01, -0.02, 0.5);
    AdvantageScopePoseBridge.TelemetryPose bluePose =
        new AdvantageScopePoseBridge.TelemetryPose(2.5, 4.1, 0.15, 1.0, 0.0, 0.0, 0.0);
    AdvantageScopePoseBridge.TelemetryPose centerPose =
        new AdvantageScopePoseBridge.TelemetryPose(-5.77, 0.0, 0.15, 1.0, 0.0, 0.0, 0.0);
    AdvantageScopePoseBridge.TelemetryPose turretPose =
        new AdvantageScopePoseBridge.TelemetryPose(0.0, 0.0, 0.35, 1.0, 0.0, 0.0, 0.0);

    List<ProjectileAerodynamicsModel.ProjectileFlightState> sourceProjectiles = new ArrayList<>();
    ProjectileAerodynamicsModel.ProjectileFlightState initialShot = sampleShot(2.5);
    sourceProjectiles.add(initialShot);

    List<AdvantageScopePoseBridge.TelemetryPose> sourceComponents = new ArrayList<>();
    sourceComponents.add(turretPose);

    YapsWorldSnapshot snapshot =
        new YapsWorldSnapshot(
            0.02,
            12.4,
            18.5,
            24.0,
            imu,
            bluePose,
            centerPose,
            sourceProjectiles,
            4,
            false,
            0.15,
            sourceComponents);

    // Mutating caller input lists after construction must not reach the snapshot.
    sourceProjectiles.clear();
    sourceProjectiles.add(sampleShot(14.0));
    sourceComponents.clear();

    assertEquals(List.of(initialShot), snapshot.activeProjectiles());
    assertEquals(List.of(turretPose), snapshot.robotComponentPoses());

    // Returned snapshot lists must reject structural mutation.
    assertThrows(
        UnsupportedOperationException.class,
        () -> snapshot.activeProjectiles().add(sampleShot(9.0)));
    assertThrows(UnsupportedOperationException.class, () -> snapshot.activeProjectiles().clear());
    assertThrows(
        UnsupportedOperationException.class, () -> snapshot.robotComponentPoses().add(bluePose));
    assertThrows(UnsupportedOperationException.class, () -> snapshot.robotComponentPoses().clear());

    // Returned double[] serializers must allocate fresh defensive copies on every call.
    double[] expectedCenterArray = new double[] {-5.77, 0.0, 0.15, 1.0, 0.0, 0.0, 0.0};
    double[] centerArrayFirst = snapshot.advantageScopeCenterPoseArray();
    assertArrayEquals(expectedCenterArray, centerArrayFirst);
    Arrays.fill(centerArrayFirst, Double.NaN);

    double[] centerArraySecond = snapshot.advantageScopeCenterPoseArray();
    assertNotSame(centerArrayFirst, centerArraySecond);
    assertArrayEquals(expectedCenterArray, centerArraySecond);

    double[] blueArrayFirst = snapshot.robotPoseBlueOrigin().toDoubleArray();
    double[] expectedBlueArray = new double[] {2.5, 4.1, 0.15, 1.0, 0.0, 0.0, 0.0};
    assertArrayEquals(expectedBlueArray, blueArrayFirst);
    Arrays.fill(blueArrayFirst, -999.0);
    assertArrayEquals(expectedBlueArray, snapshot.robotPoseBlueOrigin().toDoubleArray());
  }

  @Test
  void mutatingReturnedSnapshotArraysAndCollectionsDuringWorldRunCannotCorruptReplay() {
    SimWorldConfig baselineConfig =
        new SimWorldConfig(new RobotSimConfig().withSeed(4242L))
            .withHeadless(true)
            .withDeterminismLock(true)
            .withGamePieceCount(4)
            .withFieldOrigin(FieldOrigin.BLUE);

    List<YapsWorldSnapshot> cleanTrace = new ArrayList<>();
    try (SimWorld cleanWorld = new SimWorld(baselineConfig)) {
      cleanWorld.getGamePieces().place(0, new Translation3d(3.0, 2.0, 0.1));
      cleanWorld.launchProjectile(sampleShot(2.0));
      for (int i = 0; i < REPLAY_PERIODS; i++) {
        cleanWorld.setFieldRelativeChassisSpeeds(profileCommandAt(i));
        cleanWorld.simIterate();
        cleanTrace.add(cleanWorld.getSnapshot());
      }
    }

    SimWorldConfig hostileSinkConfig =
        new SimWorldConfig(new RobotSimConfig().withSeed(4242L))
            .withHeadless(true)
            .withDeterminismLock(true)
            .withGamePieceCount(4)
            .withFieldOrigin(FieldOrigin.BLUE);

    List<YapsWorldSnapshot> attackedTrace = new ArrayList<>();
    hostileSinkConfig.withTelemetrySink(
        runningWorld -> {
          YapsWorldSnapshot snap = runningWorld.getSnapshot();
          double[] centerPose = snap.advantageScopeCenterPoseArray();
          Arrays.fill(centerPose, 9999.0);
          double[] bluePose = snap.robotPoseBlueOrigin().toDoubleArray();
          Arrays.fill(bluePose, -9999.0);
          assertThrows(UnsupportedOperationException.class, snap.activeProjectiles()::clear);
          assertThrows(UnsupportedOperationException.class, snap.robotComponentPoses()::clear);
          assertThrows(
              UnsupportedOperationException.class,
              () -> runningWorld.getRobotPoses(FieldOrigin.BLUE).clear());
          assertThrows(
              UnsupportedOperationException.class,
              () -> runningWorld.getProjectilePoses(FieldOrigin.BLUE).clear());
          assertThrows(
              UnsupportedOperationException.class,
              () -> runningWorld.getFieldPanelPoses(FieldOrigin.BLUE).clear());
          assertThrows(
              UnsupportedOperationException.class,
              () -> runningWorld.getGamePieces().getPoses(FieldOrigin.BLUE).clear());
          assertThrows(
              UnsupportedOperationException.class,
              () -> runningWorld.getRobot(0).getDriveAdapters().clear());
          assertThrows(
              UnsupportedOperationException.class,
              () -> runningWorld.getRobot(0).getComponentBodyNames().clear());
          assertThrows(
              UnsupportedOperationException.class,
              () -> runningWorld.getRobot(0).getComponentPoses().clear());
          assertThrows(
              UnsupportedOperationException.class,
              () -> runningWorld.getFieldParts().getNames().clear());
        });

    try (SimWorld attackedWorld = new SimWorld(hostileSinkConfig)) {
      attackedWorld.getGamePieces().place(0, new Translation3d(3.0, 2.0, 0.1));
      attackedWorld.launchProjectile(sampleShot(2.0));
      for (int i = 0; i < REPLAY_PERIODS; i++) {
        attackedWorld.setFieldRelativeChassisSpeeds(profileCommandAt(i));
        attackedWorld.simIterate();
        attackedWorld.updateTelemetry();
        attackedTrace.add(attackedWorld.getSnapshot());
      }
    }

    assertEquals(cleanTrace, attackedTrace);
  }

  @Test
  void mutatingSimWorldConfigAndRobotSimConfigAfterWorldCreationDoesNotAffectRunningWorld() {
    HardwareSimulationAdapter fl = passiveAdapter("fl");
    HardwareSimulationAdapter fr = passiveAdapter("fr");
    HardwareSimulationAdapter bl = passiveAdapter("bl");
    HardwareSimulationAdapter br = passiveAdapter("br");

    SeasonFieldManifest.FieldObstacle boxA =
        SeasonFieldManifest.FieldObstacle.standingOnCarpet("box_a", 5.0, 3.0, 0.4, 0.4, 0.8);
    SeasonFieldManifest.FieldObstacle boxB =
        SeasonFieldManifest.FieldObstacle.standingOnCarpet("box_b", 8.0, 4.0, 0.5, 0.5, 1.0);
    SeasonFieldManifest.FieldObstacle[] obstacleArray = {boxA};

    RobotSimConfig sharedRobotConfig =
        new SwerveRobotSimConfig()
            .withMass(Kilograms.of(54.0))
            .withTrackWidth(Meters.of(0.58))
            .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE)
            .withDriveMotor(DCMotor.getKrakenX60Foc(1))
            .withGearing(6.12)
            .withStatorCurrentLimit(Amps.of(75.0))
            .withSupplyCurrentLimit(Amps.of(50.0))
            .withBrownoutVoltage(Volts.of(6.5))
            .withBattery(LeadAcidBatteryPreset.COMPETITION)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withCanBus(CanBusProfile.CAN_FD_SYSTEMCORE)
            .withDriveAdapters(fl, fr, bl, br)
            .withSeed(2027L);

    SimWorldConfig sharedWorldConfig =
        new SimWorldConfig(sharedRobotConfig)
            .withHeadless(true)
            .withDeterminismLock(true)
            .withRobotCount(2)
            .withGamePieceCount(3)
            .withGamePieceRadius(Meters.of(0.075))
            .withGamePieceMass(Kilograms.of(0.215))
            .withObstacles(obstacleArray)
            .withFieldOrigin(FieldOrigin.BLUE)
            .withGamePiecePeriod(Milliseconds.of(40.0));

    // Mutating the varargs backing array after withObstacles(...) must not change stored obstacles.
    obstacleArray[0] = boxB;
    assertEquals(List.of(boxA), sharedWorldConfig.getFieldObstacles());
    assertThrows(
        UnsupportedOperationException.class, () -> sharedWorldConfig.getFieldObstacles().clear());
    assertThrows(
        UnsupportedOperationException.class, () -> sharedRobotConfig.getDriveAdapters().clear());

    List<YapsWorldSnapshot> referenceSnapshots = new ArrayList<>();
    try (SimWorld referenceWorld = new SimWorld(sharedWorldConfig)) {
      for (int i = 0; i < REPLAY_PERIODS; i++) {
        referenceWorld.setFieldRelativeChassisSpeeds(profileCommandAt(i));
        referenceWorld.simIterate();
        referenceSnapshots.add(referenceWorld.getSnapshot());
      }
    }

    List<YapsWorldSnapshot> isolatedSnapshots = new ArrayList<>();
    try (SimWorld world = new SimWorld(sharedWorldConfig)) {
      // Mutate every mutable setting on both builders while the created world is active.
      sharedRobotConfig
          .withMass(Kilograms.of(22.0))
          .withTrackWidth(Meters.of(0.35))
          .withWheel(SwerveWheelPreset.ANDYMARK_HIGRIP)
          .withWheelRadius(Meters.of(0.09))
          .withCenterOfMassHeight(Meters.of(0.45))
          .withDriveMotor(DCMotor.getNeo(1))
          .withGearing(9.5)
          .withStatorCurrentLimit(Amps.of(15.0))
          .withSupplyCurrentLimit(Amps.of(12.0))
          .withBrownoutVoltage(Volts.of(11.0))
          .withBattery(LeadAcidBatteryPreset.AGED)
          .withImu(BodyFrameImuPreset.NAVX_MXP)
          .withCanBus(CanBusProfile.CAN_CLASSIC)
          .withGamePieceVariation(GamePieceVariationSpec.foamBallProductionAndAging())
          .withSeed(999_999L);

      sharedWorldConfig
          .withDeterminismLock(false)
          .withRobotCount(6)
          .withGamePieceCount(50)
          .withGamePieceRadius(Meters.of(0.15))
          .withGamePieceMass(Kilograms.of(1.5))
          .withObstacles(boxB)
          .withFieldOrigin(FieldOrigin.CENTER_RED)
          .withGamePiecePeriod(Milliseconds.of(200.0))
          .withTelemetry("MutatedTable", TelemetryVerbosity.HIGH);

      // The already-created world keeps its original lock, counts, brownout, and physics
      // parameters.
      assertEquals(2, world.getRobotCount());
      assertEquals(3, world.getGamePieces().getCount());
      assertEquals(6.5, world.getBrownoutVoltage().in(Volts), 1.0e-12);
      assertEquals(List.of(fl, fr, bl, br), world.getRobot(0).getDriveAdapters());
      assertThrows(IllegalStateException.class, () -> world.setCarpetFrictionScale(0.5));
      assertThrows(IllegalStateException.class, () -> world.setBrownoutVoltage(Volts.of(7.0)));

      for (int i = 0; i < REPLAY_PERIODS; i++) {
        world.setFieldRelativeChassisSpeeds(profileCommandAt(i));
        world.simIterate();
        isolatedSnapshots.add(world.getSnapshot());
      }
    }

    assertEquals(referenceSnapshots, isolatedSnapshots);

    // A brand-new world built from the mutated configs reflects the new settings.
    try (SimWorld mutatedWorld = new SimWorld(sharedWorldConfig)) {
      List<YapsWorldSnapshot> postMutationSnapshots = new ArrayList<>();
      for (int i = 0; i < REPLAY_PERIODS; i++) {
        mutatedWorld.setFieldRelativeChassisSpeeds(profileCommandAt(i));
        mutatedWorld.simIterate();
        postMutationSnapshots.add(mutatedWorld.getSnapshot());
      }
      assertNotEquals(referenceSnapshots, postMutationSnapshots);
    }
  }

  @Test
  void legacyBuildersAndWorldSnapshotsIsolateCallerMutations() {
    HardwareSimulationAdapter adapterOne = passiveAdapter("one");
    HardwareSimulationAdapter adapterTwo = passiveAdapter("two");

    RobotSimulationConfig.Builder robotBuilder =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.60)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withDeterministicSeed(777L)
            .withHardwareAdapter(adapterOne);

    RobotSimulationConfig builtConfig = robotBuilder.build();

    // Mutating the builder after build() must not mutate the already-built RobotSimulationConfig.
    robotBuilder
        .withRevSwerve(SwerveWheelPreset.ANDYMARK_HIGRIP, 25.0, 0.40)
        .withDriveMotor(BrushlessMotorPreset.NEO)
        .withDeterministicSeed(123L)
        .withHardwareAdapter(adapterTwo)
        .withBrownoutVoltageVolts(10.5);

    assertEquals(55.0, builtConfig.chassisMassKilograms());
    assertEquals(777L, builtConfig.deterministicSeed());
    assertEquals(List.of(adapterOne), builtConfig.adapters());
    assertThrows(UnsupportedOperationException.class, () -> builtConfig.adapters().clear());

    // Direct record constructor defensively copies caller list.
    List<HardwareSimulationAdapter> mutableAdapters = new ArrayList<>(List.of(adapterOne));
    RobotSimulationConfig directRecord =
        new RobotSimulationConfig(
            StandardArenaFieldProvider.SEASON_ID,
            builtConfig.vendorProfile(),
            builtConfig.wheelPreset(),
            builtConfig.chassisMassKilograms(),
            builtConfig.trackWidthMeters(),
            builtConfig.driveMotorPreset(),
            builtConfig.imuPreset(),
            builtConfig.deterministicSeed(),
            mutableAdapters);
    mutableAdapters.add(adapterTwo);
    assertEquals(List.of(adapterOne), directRecord.adapters());

    // SimulationWorldConfig.Builder and PhysicsKernelConfig preserve copy-on-write / value
    // isolation.
    SimulationWorldConfig.Builder kernelBuilder =
        SimulationWorldConfig.builder()
            .withGravityMetersPerSecondSquared(-9.80665)
            .withSubstepSeconds(0.001)
            .withDeterministicSeed(5150L)
            .withMaxBodies(128)
            .withMaxActuators(64)
            .withWorkerThreads(1);
    SimulationWorldConfig kernelSnap = kernelBuilder.build();
    kernelBuilder
        .withGravityMetersPerSecondSquared(-1.62)
        .withSubstepSeconds(0.004)
        .withDeterministicSeed(9L)
        .withMaxBodies(512)
        .withMaxActuators(256)
        .withWorkerThreads(4);
    assertEquals(-9.80665, kernelSnap.gravityMetersPerSecondSquared());
    assertEquals(0.001, kernelSnap.substepSeconds());
    assertEquals(5150L, kernelSnap.deterministicSeed());
    assertEquals(128, kernelSnap.maxBodies());
    assertEquals(64, kernelSnap.maxActuators());
    assertEquals(1, kernelSnap.workerThreads());

    PhysicsKernelConfig baseKernel = kernelSnap.toPhysicsKernelConfig();
    PhysicsKernelConfig derivedKernel = baseKernel.withDeterministicSeed(1L).withWorkerThreads(2);
    assertEquals(5150L, baseKernel.deterministicSeed());
    assertEquals(1, baseKernel.workerThreads());
    assertEquals(1L, derivedKernel.deterministicSeed());
    assertEquals(2, derivedKernel.workerThreads());

    // YapsWorld collection accessors return unmodifiable snapshots.
    try (YapsWorld world = YapsWorld.createHeadlessArena(builtConfig, 2, 3, 0.075)) {
      world.setGamePiecePose(0, 3.0, 2.0, 0.2, true);
      world.stepRobotPeriod();
      assertThrows(UnsupportedOperationException.class, () -> world.hardwareAdapters().clear());
      assertThrows(UnsupportedOperationException.class, () -> world.motorNames().clear());
      assertThrows(UnsupportedOperationException.class, () -> world.jointNames().clear());
      assertThrows(UnsupportedOperationException.class, () -> world.componentBodyNames().clear());
      assertThrows(
          UnsupportedOperationException.class,
          () -> world.activeGamePiecePosesBlueOrigin().clear());
      assertThrows(
          UnsupportedOperationException.class,
          () -> world.activeGamePiecePosesCenterOrigin().clear());
      assertThrows(
          UnsupportedOperationException.class, () -> world.allRobotPosesBlueOrigin().clear());
      assertThrows(
          UnsupportedOperationException.class, () -> world.allRobotPosesCenterOrigin().clear());
      assertThrows(
          UnsupportedOperationException.class,
          () -> world.flexingFieldPanelPosesBlueOrigin().clear());
    }
  }

  @Test
  void fieldConfigsManifestsAndRobotModelsDefensivelyCopyInputCollections() {
    List<ArenaFieldConfig.FieldRamp> ramps =
        new ArrayList<>(
            List.of(
                new ArenaFieldConfig.FieldRamp(
                    "ramp_one", 4.0, 2.0, 1.0, 1.5, 0.15, FieldMaterialPreset.HDPE)));
    List<ArenaFieldConfig.ScoringFunnel> funnels =
        new ArrayList<>(
            List.of(
                new ArenaFieldConfig.ScoringFunnel(
                    "funnel_one",
                    AllianceColor.BLUE,
                    4.5,
                    4.0,
                    1.8,
                    1.2,
                    0.5,
                    0.25,
                    30.0,
                    1.5,
                    FieldMaterialPreset.POLYCARBONATE,
                    null)));
    List<ArenaFieldConfig.BackstopNet> nets =
        new ArrayList<>(
            List.of(
                new ArenaFieldConfig.BackstopNet(
                    "net_one", 5.1, 4.0, 2.2, 1.2, 1.0, 12.0, 1.2, FieldMaterialPreset.NETTING)));

    ArenaFieldConfig fieldConfig = new ArenaFieldConfig(16.54, 8.07, null, ramps, funnels, nets);
    ramps.clear();
    funnels.clear();
    nets.clear();

    assertEquals(1, fieldConfig.ramps().size());
    assertEquals(1, fieldConfig.funnels().size());
    assertEquals(1, fieldConfig.backstopNets().size());
    assertThrows(UnsupportedOperationException.class, () -> fieldConfig.ramps().clear());
    assertThrows(UnsupportedOperationException.class, () -> fieldConfig.funnels().clear());
    assertThrows(UnsupportedOperationException.class, () -> fieldConfig.backstopNets().clear());

    // Deprecated ArenaFieldSpec and SimWorldConfig.withObstacles(List) also copy caller lists.
    List<ArenaFieldSpec.BumpRamp> specRamps =
        new ArrayList<>(
            List.of(
                new ArenaFieldSpec.BumpRamp(
                    "spec_ramp", 4.0, 2.0, 1.0, 1.5, 0.15, FieldMaterialPreset.HDPE)));
    List<ArenaFieldSpec.HubFunnel> specFunnels =
        new ArrayList<>(
            List.of(
                new ArenaFieldSpec.HubFunnel(
                    "spec_funnel",
                    "BLUE",
                    4.5,
                    4.0,
                    1.8,
                    1.2,
                    0.5,
                    0.25,
                    30.0,
                    1.5,
                    FieldMaterialPreset.POLYCARBONATE)));
    ArenaFieldSpec.PerimeterSpec specPerimeter =
        new ArenaFieldSpec.PerimeterSpec(
            2.13, 0.51, 45000.0, 2400.0, 0.035, FieldMaterialPreset.POLYCARBONATE);
    ArenaFieldSpec fieldSpec = new ArenaFieldSpec(specPerimeter, specRamps, specFunnels);
    specRamps.clear();
    specFunnels.clear();
    assertEquals(1, fieldSpec.ramps().size());
    assertEquals(1, fieldSpec.funnels().size());
    assertThrows(UnsupportedOperationException.class, () -> fieldSpec.ramps().clear());
    assertThrows(UnsupportedOperationException.class, () -> fieldSpec.funnels().clear());

    List<YapsWorld.ArenaObstacle> legacyBoxes =
        new ArrayList<>(List.of(new YapsWorld.ArenaObstacle(2.0, 2.0, 3.0, 3.0, 1.0)));
    SimWorldConfig worldConfig =
        new SimWorldConfig(new RobotSimConfig()).withObstacles(legacyBoxes);
    legacyBoxes.clear();
    assertEquals(1, worldConfig.getObstacles().size());
    assertEquals(1, worldConfig.getFieldObstacles().size());
    assertThrows(UnsupportedOperationException.class, () -> worldConfig.getObstacles().clear());

    // SeasonFieldManifest and RobotModel copy input lists and preserve immutability.
    List<SeasonFieldManifest.FieldObstacle> manifestBoxes =
        new ArrayList<>(
            List.of(
                SeasonFieldManifest.FieldObstacle.standingOnCarpet(
                    "pillar", 4.0, 4.0, 0.3, 0.3, 1.2)));
    SeasonFieldManifest manifest =
        new SeasonFieldManifest(
            "custom-field",
            "Custom Field",
            16.54,
            8.21,
            1.1,
            8,
            "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
            manifestBoxes);
    manifestBoxes.clear();
    assertEquals(1, manifest.obstacles().size());
    assertThrows(UnsupportedOperationException.class, () -> manifest.obstacles().clear());

    // Custom SeasonFieldProvider mutated externally after SimWorld creation cannot alter world
    // state.
    List<SeasonFieldManifest.FieldObstacle> dynamicProviderBoxes =
        new ArrayList<>(
            List.of(
                SeasonFieldManifest.FieldObstacle.standingOnCarpet(
                    "static_post", 6.0, 4.0, 0.25, 0.25, 1.0)));
    SeasonFieldProvider customProvider =
        new SeasonFieldProvider() {
          @Override
          public String seasonIdentifier() {
            return "mutable-provider-test";
          }

          @Override
          public SeasonFieldManifest manifest() {
            return new SeasonFieldManifest(
                "mutable-provider-test",
                "Mutable Provider Test",
                16.54,
                8.21,
                1.1,
                4,
                "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789",
                dynamicProviderBoxes);
          }

          @Override
          public String mjcfFieldFragment() {
            return "";
          }
        };
    try (SimWorld world =
        new SimWorld(
            new SimWorldConfig(new RobotSimConfig())
                .withHeadless(true)
                .withSeasonField(customProvider))) {
      dynamicProviderBoxes.clear();
      assertEquals(1, world.getFieldManifest().obstacles().size());
    }

    String mjcf =
        ArticulatedMechanismMjcfBuilder.create()
            .withTurret(2.5, -1.5, 1.5, 0.02)
            .buildRobotModel()
            .mjcfXml();
    List<String> componentNames = new ArrayList<>(List.of("turret"));
    RobotModel robotModel = new RobotModel(mjcf, null, "robot_chassis", 0.25, componentNames);
    componentNames.clear();
    assertEquals(List.of("turret"), robotModel.componentBodyNames());
    assertThrows(
        UnsupportedOperationException.class, () -> robotModel.componentBodyNames().clear());

    String[] bodyNameArray = {"turret"};
    RobotModel fromVarargs = robotModel.withComponentBodies(bodyNameArray);
    bodyNameArray[0] = "corrupted_body";
    assertEquals(List.of("turret"), fromVarargs.componentBodyNames());
  }

  @Test
  void determinismLockEnforcesImmutableRuntimePhysicsAndRejectsLiveTuningSinks() {
    SimWorldTelemetrySink liveTuningSink =
        new SimWorldTelemetrySink() {
          @Override
          public void publish(final SimWorld world) {
            world.setBrownoutVoltage(Volts.of(9.0));
          }

          @Override
          public boolean isLiveTuning() {
            return true;
          }
        };

    SimWorldConfig conflictingConfig =
        new SimWorldConfig(new RobotSimConfig())
            .withHeadless(true)
            .withTelemetrySink(liveTuningSink)
            .withDeterminismLock(true);

    assertThrows(RobotSimConfigurationException.class, () -> new SimWorld(conflictingConfig));

    // Ordering independence: attaching the live-tuning sink after locking is also rejected.
    SimWorldConfig reverseOrderConfig =
        new SimWorldConfig(new RobotSimConfig())
            .withHeadless(true)
            .withDeterminismLock(true)
            .withTelemetrySink(liveTuningSink);
    assertThrows(RobotSimConfigurationException.class, () -> new SimWorld(reverseOrderConfig));

    // A read-only sink that attempts runtime tuning inside publish() is blocked by the lock.
    SimWorldTelemetrySink sneakyTuningSink =
        runningWorld -> runningWorld.setCarpetFrictionScale(0.2);
    SimWorldConfig lockedWithSneakySink =
        new SimWorldConfig(new RobotSimConfig().withSeed(31415L))
            .withHeadless(true)
            .withDeterminismLock(true)
            .withTelemetrySink(sneakyTuningSink);

    try (SimWorld lockedWorld = new SimWorld(lockedWithSneakySink)) {
      lockedWorld.setFieldRelativeChassisSpeeds(new ChassisVelocities(-3.0, 0.0, 0.0));
      lockedWorld.simIterate();
      YapsWorldSnapshot beforeFailedPublish = lockedWorld.getSnapshot();

      assertThrows(IllegalStateException.class, lockedWorld::updateTelemetry);
      assertEquals(1.0, lockedWorld.getCarpetFrictionScale());
      assertFalse(lockedWorld.isTunedRun());
      assertEquals(beforeFailedPublish, lockedWorld.getSnapshot());
    }
  }

  @Test
  void nativeBridgeBodyStateArraysAndMetadataListsCannotCorruptKernelWhenNativeIsPresent() {
    RigidBodySnapshot snapshotA =
        new RigidBodySnapshot(
            1, 0, 1.0, 2.0, 0.5, 1.0, 0.0, 0.0, 0.0, 0.5, -0.2, 0.1, 0.0, 0.0, 1.2);
    RigidBodySnapshot snapshotB =
        new RigidBodySnapshot(
            1, 0, 1.0, 2.0, 0.5, 1.0, 0.0, 0.0, 0.0, 0.5, -0.2, 0.1, 0.0, 0.0, 1.2);
    assertEquals(snapshotA, snapshotB);
    assertEquals(13, NativePhysicsBridge.BODY_STATE_VALUES);

    Path library = NativeLibraryTestSupport.resolve();
    if (!Files.isRegularFile(library)) {
      return;
    }

    String sceneXml =
        MjcfSceneBuilder.named("determinism_copy_check")
            .withFreeSphere("ball", 1.0, 2.0, 0.5, 0.075, 0.215, SurfaceMaterial.FUEL_FOAM)
            .build();

    try (NativePhysicsBridge bridgeA =
            NativePhysicsBridge.open(library, new PhysicsKernelConfig());
        NativePhysicsBridge bridgeB =
            NativePhysicsBridge.open(library, new PhysicsKernelConfig())) {
      if (!bridgeA.isMujocoEnabled()) {
        return;
      }

      bridgeA.loadMjcf(sceneXml);
      bridgeB.loadMjcf(sceneXml);

      assertThrows(UnsupportedOperationException.class, () -> bridgeA.bodyNames().clear());
      assertThrows(UnsupportedOperationException.class, () -> bridgeA.jointNames().clear());
      assertThrows(UnsupportedOperationException.class, () -> bridgeA.actuatorNames().clear());

      double[] callerStateBuffer = new double[NativePhysicsBridge.BODY_STATE_VALUES];
      for (int step = 0; step < 25; step++) {
        bridgeA.step(0.002);
        bridgeB.step(0.002);

        bridgeA.copyBodyState(0, callerStateBuffer);
        Arrays.fill(callerStateBuffer, Double.NaN);

        RigidBodySnapshot snapA = bridgeA.readBodySnapshot(0);
        RigidBodySnapshot snapB = bridgeB.readBodySnapshot(0);
        assertEquals(snapB, snapA);
      }
    }

    // Also verify custom-robot component pose list isolation in SimWorld when MuJoCo is active.
    RobotModel articulated =
        ArticulatedMechanismMjcfBuilder.create()
            .withTurret(2.5, -Math.PI, Math.PI, 0.02)
            .buildRobotModel();
    SimWorldConfig nativeRobotConfig =
        new SimWorldConfig(new RobotSimConfig().withRobotModel(articulated).withSeed(8080L))
            .withDeterminismLock(true);
    try (SimWorld world = new SimWorld(nativeRobotConfig, library)) {
      world.simIterate();
      YapsWorldSnapshot snap = world.getSnapshot();
      assertEquals(1, snap.robotComponentPoses().size());
      assertThrows(UnsupportedOperationException.class, () -> snap.robotComponentPoses().clear());
      List<Pose3d> componentPoses = world.getRobot(0).getComponentPoses();
      assertEquals(1, componentPoses.size());
      assertThrows(UnsupportedOperationException.class, componentPoses::clear);
    }
  }
}
