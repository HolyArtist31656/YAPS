// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.sensors.BodyFrameImuPreset;
import yaps.spi.HardwareSimulationAdapter;

/** End-to-end tests for the unified YapsWorld runtime in headless and live MuJoCo FFM modes. */
final class YapsWorldRuntimeTest {

  @Test
  void headlessWorldStepsCoupledElectricalImuProjectilesAndAdaptersDeterministically() {
    AtomicInteger publishCountA = new AtomicInteger();
    HardwareSimulationAdapter adapterA =
        new HardwareSimulationAdapter() {
          @Override
          public String adapterName() {
            return "test-drive-adapter";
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
              final double simulatedTimeSeconds) {
            publishCountA.incrementAndGet();
          }
        };

    RobotSimulationConfig configA =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withDeterministicSeed(1337L)
            .withHardwareAdapter(adapterA)
            .build();
    RobotSimulationConfig configB =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withImu(BodyFrameImuPreset.PIGEON_TWO)
            .withDeterministicSeed(1337L)
            .build();

    ProjectileAerodynamicsModel.ProjectileFlightState shot =
        new ProjectileAerodynamicsModel.ProjectileFlightState(
            new AerodynamicVector(2.0, 4.0, 1.0),
            new AerodynamicVector(12.0, 0.0, 8.0),
            new AerodynamicVector(0.0, -70.0, 0.0));

    YapsWorldSnapshot snapA;
    YapsWorldSnapshot snapB;
    try (YapsWorld worldA = YapsWorld.createHeadless(configA);
        YapsWorld worldB = YapsWorld.createHeadless(configB)) {
      worldA.setDriveModuleVoltages(6.0, 6.0, 6.0, 6.0);
      worldB.setDriveModuleVoltages(6.0, 6.0, 6.0, 6.0);
      worldA.launchProjectile(shot);
      worldB.launchProjectile(shot);

      snapA = worldA.stepRobotPeriod();
      snapB = worldB.stepRobotPeriod();
      for (int i = 1; i < 25; i++) {
        snapA = worldA.stepRobotPeriod();
        snapB = worldB.stepRobotPeriod();
      }
    }

    assertEquals(0.5, snapA.simulatedTimeSeconds(), 1.0e-9);
    assertEquals(125, publishCountA.get());
    assertTrue(snapA.batteryVoltageVolts() < 12.8 && snapA.batteryVoltageVolts() > 6.0);
    assertTrue(snapA.peakMotorWindingTempCelsius() > 22.0);
    assertTrue(snapA.robotPoseBlueOrigin().xMeters() > 2.2);
    assertEquals(1, snapA.activeProjectiles().size());
    assertTrue(snapA.activeProjectiles().get(0).positionMeters().x() > 6.0);
    assertEquals(7, snapA.advantageScopeCenterPoseArray().length);
    assertEquals(snapA.imuSample(), snapB.imuSample());
    assertEquals(snapA.batteryVoltageVolts(), snapB.batteryVoltageVolts(), 1.0e-12);
  }

  @Test
  void liveMujocoWorldStepsNativeBridgeWhenLibraryPropertyIsConfigured() {
    String libProp = System.getProperty("yaps.native.library");
    if (libProp == null || libProp.isBlank() || !Files.exists(Path.of(libProp))) {
      return;
    }

    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withPhoenixSwerve(SwerveWheelPreset.COLSON_PERFORMA_FRESH, 58.0, 0.62)
            .withDeterministicSeed(2026L)
            .build();

    try (YapsWorld world = YapsWorld.create(config, Path.of(libProp))) {
      world.setDriveModuleVoltages(4.0, 4.0, 4.0, 4.0);
      YapsWorldSnapshot snap = world.stepRobotPeriod();
      for (int i = 1; i < 10; i++) {
        snap = world.stepRobotPeriod();
      }
      assertTrue(snap.mujocoNativeActive());
      assertEquals(0.2, snap.simulatedTimeSeconds(), 1.0e-9);
      assertTrue(Double.isFinite(snap.robotPoseBlueOrigin().zMeters()));
      assertTrue(snap.robotPoseBlueOrigin().xMeters() > 2.05);
    }
  }

  @Test
  void holonomicSwerveTracksVelocityAndStopsAtArenaPerimeterWallInLiveMujoco() {
    String libProp = System.getProperty("yaps.native.library");
    if (libProp == null || libProp.isBlank() || !Files.exists(Path.of(libProp))) {
      return;
    }
    RobotSimulationConfig config =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
            .withDeterministicSeed(2027L)
            .build();
    try (YapsWorld world = YapsWorld.create(config, Path.of(libProp))) {
      world.setHolonomicDriveTarget(0.0, 4.0, 0.0);
      YapsWorldSnapshot snap = world.stepRobotPeriod();
      for (int i = 1; i < 120; i++) {
        snap = world.stepRobotPeriod();
      }
      assertTrue(snap.mujocoNativeActive());
      assertTrue(snap.robotPoseBlueOrigin().yMeters() > 6.5);
      assertTrue(snap.robotPoseBlueOrigin().yMeters() < world.fieldManifest().fieldWidthMeters());
    }
  }
}
