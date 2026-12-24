// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.electrical.LeadAcidBatteryPreset;
import yaps.core.electrical.MotorThermalPreset;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.FieldOrigin;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.sensors.BodyFrameImuPreset;

/**
 * Verifies that {@link RobotSimConfig} describes the same robot as {@link RobotSimulationConfig},
 * to the last bit.
 */
@SuppressWarnings("deprecation") // Compares with the API that RobotSimConfig replaces.
final class RobotSimConfigParityTest {

  private static final int PERIODS = 150;

  private static double[] speedsAt(final int period) {
    return new double[] {
      3.5 * Math.sin(0.07 * period), 2.0 * Math.cos(0.05 * period), period < 75 ? 2.0 : -3.0
    };
  }

  private static List<YapsWorldSnapshot> run(final RobotSimulationConfig config) {
    List<YapsWorldSnapshot> stream = new ArrayList<>();
    try (YapsWorld world = YapsWorld.createHeadless(config)) {
      for (int i = 0; i < PERIODS; i++) {
        double[] speeds = speedsAt(i);
        world.setHolonomicDriveTarget(speeds[0], speeds[1], speeds[2]);
        stream.add(world.stepRobotPeriod());
      }
    }
    return stream;
  }

  private static List<YapsWorldSnapshot> run(final SimWorld world) {
    List<YapsWorldSnapshot> stream = new ArrayList<>();
    for (int i = 0; i < PERIODS; i++) {
      double[] speeds = speedsAt(i);
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(speeds[0], speeds[1], speeds[2]));
      world.simIterate();
      stream.add(world.getSnapshot());
    }
    return stream;
  }

  /** Uses the blue origin, as the engine that it is compared with. */
  private static SimWorld headless(final RobotSimConfig config) {
    return new SimWorld(
        new SimWorldConfig(config).withHeadless(true).withFieldOrigin(FieldOrigin.BLUE));
  }

  private static List<YapsWorldSnapshot> run(final RobotSimConfig config) {
    try (SimWorld world = headless(config)) {
      return run(world);
    }
  }

  /** Records compare doubles by their bits, so equal streams are bit-identical. */
  @Test
  void defaultsGiveTheSameStreamAsTheBuilder() {
    RobotSimConfig config = new RobotSimConfig();
    assertEquals(4.0, config.getWheelRadius().in(Inches) * 2.0, 1.0e-12);
    assertEquals(RobotSimulationConfig.builder().build(), config.toImmutableConfig());

    List<YapsWorldSnapshot> stream = run(config);
    assertEquals(run(RobotSimulationConfig.builder().build()), stream);
    // The stream must depend on the seed and move, or equality would prove nothing.
    assertNotEquals(run(new RobotSimConfig().withSeed(7L)), stream);
    assertTrue(Math.abs(stream.getLast().robotPoseBlueOrigin().xMeters() - 2.0) > 0.1);
  }

  @Test
  void everySetterGivesTheSameStreamAsItsBuilderMethod() {
    GamePieceVariationSpec variation = GamePieceVariationSpec.rebuiltProductionAndAging();
    RobotSimulationConfig legacy =
        RobotSimulationConfig.builder()
            .withYassSwerve(SwerveWheelPreset.NEOPRENE_TREAD, 61.5, 0.53)
            .withWheelRadiusMeters(0.049)
            .withCenterOfMassHeightMeters(0.31)
            .withDriveMotor(BrushlessMotorPreset.NEO_VORTEX)
            .withDriveGearRatio(5.9)
            .withDriveCurrentLimits(70.0, 45.0)
            .withBrownoutVoltageVolts(6.3)
            .withBatteryPack(LeadAcidBatteryPreset.AGED)
            .withImu(BodyFrameImuPreset.NAVX_MXP)
            .withGamePieceVariation(variation)
            .withDeterministicSeed(3847L)
            .build();
    RobotSimConfig config =
        new RobotSimConfig()
            .withMass(Kilograms.of(61.5))
            .withTrackWidth(Meters.of(0.53))
            .withWheel(SwerveWheelPreset.NEOPRENE_TREAD)
            .withWheelRadius(Meters.of(0.049))
            .withCenterOfMassHeight(Meters.of(0.31))
            .withDriveMotor(DCMotor.getNeoVortex(1))
            .withGearing(5.9)
            .withStatorCurrentLimit(Amps.of(70.0))
            .withSupplyCurrentLimit(Amps.of(45.0))
            .withBrownoutVoltage(Volts.of(6.3))
            .withBattery(LeadAcidBatteryPreset.AGED)
            .withImu(BodyFrameImuPreset.NAVX_MXP)
            .withGamePieceVariation(variation)
            .withSeed(3847L);
    assertEquals(legacy, config.toImmutableConfig());
    assertEquals(run(legacy), run(config));
  }

  @Test
  void aWheelSetsItsOwnRadius() {
    RobotSimConfig config = new RobotSimConfig().withWheel(SwerveWheelPreset.ANDYMARK_HIGRIP);
    assertEquals(0.0762, config.getWheelRadius().in(Meters));
    assertEquals(0.0762, config.toImmutableConfig().wheelRadiusMeters());

    config.withWheelRadius(Meters.of(0.075));
    assertEquals(0.075, config.toImmutableConfig().wheelRadiusMeters());
    assertEquals(SwerveWheelPreset.ANDYMARK_HIGRIP, config.toImmutableConfig().wheelPreset());
  }

  @Test
  void changingTheConfigLaterDoesNotChangeAnExistingWorld() {
    RobotSimConfig config = new RobotSimConfig();
    List<YapsWorldSnapshot> expected = run(new RobotSimConfig());
    try (SimWorld world = headless(config)) {
      config
          .withMass(Kilograms.of(20.0))
          .withWheel(SwerveWheelPreset.ANDYMARK_HIGRIP)
          .withDriveMotor(DCMotor.getNeo(1))
          .withSeed(1L);
      assertEquals(expected, run(world));
    }
    assertNotEquals(expected, run(config));
  }

  @Test
  void wpilibMotorsTakeTheConstantsOfTheirPreset() {
    Map<DCMotor, BrushlessMotorPreset> presets =
        Map.of(
            DCMotor.getKrakenX60Foc(1), BrushlessMotorPreset.KRAKEN_X60_FOC,
            DCMotor.getKrakenX60(1), BrushlessMotorPreset.KRAKEN_X60_TRAPEZOIDAL,
            DCMotor.getKrakenX44Foc(1), BrushlessMotorPreset.KRAKEN_X44_FOC,
            DCMotor.getKrakenX44(1), BrushlessMotorPreset.KRAKEN_X44_TRAPEZOIDAL,
            DCMotor.getNeoVortex(1), BrushlessMotorPreset.NEO_VORTEX,
            DCMotor.getNeo(1), BrushlessMotorPreset.NEO,
            DCMotor.getFalcon500Foc(1), BrushlessMotorPreset.FALCON_500_FOC,
            DCMotor.getFalcon500(1), BrushlessMotorPreset.FALCON_500_TRAPEZOIDAL);
    presets.forEach(
        (motor, preset) ->
            assertEquals(
                preset,
                new RobotSimConfig().withDriveMotor(motor).toImmutableConfig().driveMotorPreset()));
  }

  @Test
  void anUnknownMotorKeepsItsConstantsAndUsesTheClosestThermalData() {
    DCMotor custom = new DCMotor(12.0, 3.4, 170.0, 1.5, 590.0, 1);
    RobotSimConfig config = new RobotSimConfig().withDriveMotor(custom);
    BrushlessMotorPreset motor = config.toImmutableConfig().driveMotorPreset();
    assertEquals(3.4, motor.stallTorqueNm());
    assertEquals(590.0, motor.freeSpeedRadPerSec(), 1.0e-9);
    assertEquals(MotorThermalPreset.NEO_VORTEX, config.getMotorThermal());

    config.withMotorThermal(MotorThermalPreset.NEO);
    assertEquals(
        BrushlessMotorPreset.NEO.windingThermalCapJPerK(),
        config.toImmutableConfig().driveMotorPreset().windingThermalCapJPerK());
  }

  private static void assertNamesMethod(final String method, final Executable mistake) {
    RobotSimConfigurationException error =
        assertThrows(RobotSimConfigurationException.class, mistake);
    assertInstanceOf(IllegalArgumentException.class, error);
    String message = String.valueOf(error.getMessage());
    assertTrue(message.contains(method), message);
  }

  @Test
  void mistakesNameTheMethodToFix() {
    RobotSimConfig config = new RobotSimConfig();
    assertNamesMethod("withMass", () -> config.withMass(Kilograms.of(0.0)));
    assertNamesMethod("withTrackWidth", () -> config.withTrackWidth(Meters.of(-0.5)));
    assertNamesMethod("withWheelRadius", () -> config.withWheelRadius(Meters.of(Double.NaN)));
    assertNamesMethod(
        "withCenterOfMassHeight",
        () -> config.withCenterOfMassHeight(Meters.of(Double.POSITIVE_INFINITY)));
    assertNamesMethod("withGearing", () -> config.withGearing(0.0));
    assertNamesMethod("withStatorCurrentLimit", () -> config.withStatorCurrentLimit(Amps.of(0.0)));
    assertNamesMethod("withSupplyCurrentLimit", () -> config.withSupplyCurrentLimit(Amps.of(-1.0)));
    assertNamesMethod("withBrownoutVoltage", () -> config.withBrownoutVoltage(Volts.of(-1.0)));
    assertNamesMethod(
        "withDriveMotor",
        () -> config.withDriveMotor(new DCMotor(12.0, Double.NaN, 100.0, 1.0, 500.0, 1)));
    // A rejected value leaves the config usable.
    assertEquals(RobotSimulationConfig.builder().build(), config.toImmutableConfig());

    SimWorldConfig world = new SimWorldConfig(config);
    assertNamesMethod("withRobotCount", () -> world.withRobotCount(0));
    assertNamesMethod("withRobotCount", () -> world.withRobotCount(7));
    assertNamesMethod("withGamePieceCount", () -> world.withGamePieceCount(-1));
    assertNamesMethod("withGamePieceRadius", () -> world.withGamePieceRadius(Meters.of(0.0)));
    assertNamesMethod("withGamePieceMass", () -> world.withGamePieceMass(Kilograms.of(-0.1)));
  }
}
