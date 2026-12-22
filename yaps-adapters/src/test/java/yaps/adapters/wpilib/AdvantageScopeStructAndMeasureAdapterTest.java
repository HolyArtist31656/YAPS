// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import java.nio.ByteBuffer;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.struct.StructBuffer;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.sensors.AdvantageScopePoseBridge;

final class AdvantageScopeStructAndMeasureAdapterTest {

  @Test
  void pose3dStructSerializationPreservesCenterAndBluePoses() {
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 56.0, 0.60)
            .build();
    try (YapsWorld world = YapsWorld.createHeadless(cfg)) {
      YapsMeasureAdapter.setRobotPose(
          world,
          new Pose3d(new Translation3d(4.25, 3.10, 0.25), new Rotation3d(0.0, 0.0, 0.5)),
          true);
      YapsWorldSnapshot snap = world.stepRobotPeriod();

      Pose3d center = YapsAdvantageScopeTelemetry.toCenterOriginPose3d(snap);
      Pose3d blue = YapsAdvantageScopeTelemetry.toBlueOriginPose3d(snap);
      assertEquals(4.25, blue.getX(), 1e-3);
      assertEquals(3.10, blue.getY(), 1e-3);
      assertEquals(0.25, blue.getZ(), 1e-3);

      StructBuffer<Pose3d> buffer = StructBuffer.create(Pose3d.struct);
      ByteBuffer encoded = buffer.write(center);
      encoded.flip();
      assertEquals(Pose3d.struct.getSize(), encoded.remaining());
      Pose3d decoded = buffer.read(encoded);
      assertEquals(center.getX(), decoded.getX(), 1e-9);
      assertEquals(center.getY(), decoded.getY(), 1e-9);
      assertEquals(center.getZ(), decoded.getZ(), 1e-9);
      assertEquals(center.getRotation().getZ(), decoded.getRotation().getZ(), 1e-9);

      assertEquals(0, YapsAdvantageScopeTelemetry.toProjectilePoses3d(snap).length);
    }
  }

  /** AdvantageScope draws a robot model with its origin on the carpet. */
  @Test
  void robotPoseIsPublishedAtTheCarpetForAnyOriginHeight() {
    var pose = new AdvantageScopePoseBridge.TelemetryPose(1.0, 2.0, 0.30, 1.0, 0.0, 0.0, 0.0);
    assertEquals(
        0.15,
        YapsAdvantageScopeTelemetry.toFloorAlignedRobotPose3d(
                pose, YapsWorld.BUILT_IN_ORIGIN_HEIGHT_METERS)
            .getZ(),
        1e-9);
    assertEquals(
        0.30, YapsAdvantageScopeTelemetry.toFloorAlignedRobotPose3d(pose, 0.0).getZ(), 1e-9);
  }

  @Test
  void measureAdapterReusesMutableInstancesAcrossTicks() {
    RobotSimulationConfig cfg =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 56.0, 0.60)
            .build();
    YapsMeasureAdapter adapter = new YapsMeasureAdapter();
    try (YapsWorld world = YapsWorld.createHeadless(cfg)) {
      YapsMeasureAdapter.setRobotPose(world, Meters.of(2.5), Meters.of(3.5), Degrees.of(90.0));
      YapsMeasureAdapter.setHolonomicDriveTarget(
          world, MetersPerSecond.of(2.0), MetersPerSecond.of(0.0), RadiansPerSecond.of(0.0));
      YapsMeasureAdapter.setDriveModuleVoltages(
          world, Volts.of(6.0), Volts.of(6.0), Volts.of(6.0), Volts.of(6.0));

      adapter.updateFrom(world.stepRobotPeriod());
      Voltage v1 = adapter.batteryVoltage();
      Current c1 = adapter.supplyCurrent();
      Temperature t1 = adapter.peakMotorTemperature();
      Distance x1 = adapter.robotX();
      assertEquals(2.5, x1.in(Meters), 1.0e-9);
      assertTrue(v1.in(Volts) > 10.0);
      assertTrue(c1.in(Amps) > 0.0);
      assertTrue(t1.in(Celsius) >= 22.0);

      YapsWorldSnapshot snap2 = world.stepRobotPeriod();
      adapter.updateFrom(snap2);
      // The robot faces +Y, so driving forward moves it along Y and leaves X alone.
      assertTrue(adapter.robotY().in(Meters) > 3.5);
      assertEquals(2.5, adapter.robotX().in(Meters), 1.0e-9);
      Distance cachedX = adapter.robotX();
      adapter.updateFrom(snap2);
      assertSame(cachedX, adapter.robotX());
    }
  }
}
