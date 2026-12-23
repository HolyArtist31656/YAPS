// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;

/** Verifies that the configured wheel, gear ratio and wheel radius reach the drive model. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class DriveWheelPresetTractionTest {

  private static final double RATIO_TOLERANCE = 0.05;

  /**
   * High current limits on a light robot keep every wheel under test limited by traction. The low
   * center of mass keeps all four wheels loaded, because the grippiest tread would otherwise bring
   * the robot to the edge of a wheelie.
   */
  private static RobotSimulationConfig tractionLimited(final SwerveWheelPreset wheel) {
    return RobotSimulationConfig.builder()
        .withYassSwerve(wheel, 40.0, 0.60)
        .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
        .withDriveCurrentLimits(120.0, 100.0)
        .withCenterOfMassHeightMeters(0.05)
        .build();
  }

  private static double peakAcceleration(final SwerveWheelPreset wheel, final boolean holonomic) {
    try (YapsWorld world =
        YapsWorld.create(tractionLimited(wheel), NativeLibraryTestSupport.requireMujoco())) {
      world.setRobotPose(4.0, 4.0, 0.15, 0.0, true);
      for (int tick = 0; tick < 25; tick++) {
        world.stepRobotPeriod();
      }
      if (holonomic) {
        world.setHolonomicDriveTarget(4.0, 0.0, 0.0);
      } else {
        world.setDriveModuleVoltages(12.0, 12.0, 12.0, 12.0);
      }
      double peak = 0.0;
      for (int tick = 0; tick < 5; tick++) {
        peak = Math.max(peak, world.stepRobotPeriod().imuSample().accelXMpsSq());
      }
      return peak;
    }
  }

  @Test
  void peakAccelerationScalesWithWheelFriction() {
    SwerveWheelPreset reference = SwerveWheelPreset.BILLET_BLUE_NITRILE;
    SwerveWheelPreset[] wheels = {
      SwerveWheelPreset.COLSON_PERFORMA_WORN,
      SwerveWheelPreset.COLSON_PERFORMA_FRESH,
      SwerveWheelPreset.NEOPRENE_TREAD,
      SwerveWheelPreset.BILLET_BLUE_NITRILE_SPECTRUM,
      SwerveWheelPreset.VEX_GRIP_V2,
      SwerveWheelPreset.PRINTED_TPU_90A
    };
    for (boolean holonomic : new boolean[] {false, true}) {
      double referencePeak = peakAcceleration(reference, holonomic);
      assertEquals(reference.staticFrictionLongitudinal() * 9.80665, referencePeak, 0.6);
      for (SwerveWheelPreset wheel : wheels) {
        double expected =
            wheel.staticFrictionLongitudinal() / reference.staticFrictionLongitudinal();
        double actual = peakAcceleration(wheel, holonomic) / referencePeak;
        assertEquals(
            expected,
            actual,
            expected * RATIO_TOLERANCE,
            wheel.name() + (holonomic ? " (holonomic)" : " (open loop)"));
      }
    }
  }

  /** Steady speed at 8 V, which stays below the sagging bus voltage so nothing is clamped. */
  private static double steadySpeed(final RobotSimulationConfig config) {
    try (YapsWorld world = YapsWorld.createHeadless(config)) {
      world.setDriveModuleVoltages(8.0, 8.0, 8.0, 8.0);
      double before = 0.0;
      double after = 0.0;
      for (int tick = 0; tick < 250; tick++) {
        before = after;
        after = world.stepRobotPeriod().robotPoseBlueOrigin().xMeters();
      }
      return (after - before) / 0.02;
    }
  }

  @Test
  void gearRatioAndWheelRadiusSetDriveSpeed() {
    SwerveWheelPreset wheel = SwerveWheelPreset.ANDYMARK_HIGRIP;
    RobotSimulationConfig.Builder builder =
        RobotSimulationConfig.builder()
            .withYassSwerve(wheel, 40.0, 0.60)
            .withDriveMotor(BrushlessMotorPreset.KRAKEN_X60_FOC)
            .withDriveCurrentLimits(60.0, 40.0);
    RobotSimulationConfig standard = builder.build();
    RobotSimulationConfig fast = builder.withDriveGearRatio(5.14).build();
    RobotSimulationConfig large =
        builder.withDriveGearRatio(6.75).withWheelRadiusMeters(wheel.radiusMeters()).build();

    // 5785 rpm / 60 * 2 pi / 6.75 * 0.0508 m.
    assertEquals(4.559, standard.driveFreeSpeedMps(), 0.001);
    assertEquals(5.987, fast.driveFreeSpeedMps(), 0.001);
    assertEquals(6.839, large.driveFreeSpeedMps(), 0.001);

    double standardSpeed = steadySpeed(standard);
    assertEquals(4.559 * 8.0 / 12.0, standardSpeed, 0.15);
    assertEquals(6.75 / 5.14, steadySpeed(fast) / standardSpeed, 0.05);
    assertEquals(0.0762 / 0.0508, steadySpeed(large) / standardSpeed, 0.075);
  }

  @Test
  void invalidGearingIsRejected() {
    var builder = RobotSimulationConfig.builder().withDriveGearRatio(0.0);
    assertThrows(IllegalArgumentException.class, builder::build);
    var wheel = RobotSimulationConfig.builder().withWheelRadiusMeters(Double.NaN);
    assertThrows(IllegalArgumentException.class, wheel::build);
  }
}
