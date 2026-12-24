// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import java.lang.reflect.Method;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.electrical.MotorThermalPreset;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;

/** Verifies the defaults of {@link SwerveRobotSimConfig} and that they reach the simulation. */
@SuppressWarnings("deprecation") // RobotSimulationConfig is still the engine's own format.
final class SwerveRobotSimConfigTest {

  @Test
  void startsWithTheSwerveDriveOfTheYamsDocs() {
    SwerveRobotSimConfig config = new SwerveRobotSimConfig();
    assertEquals(0.6, config.getTrackWidth().in(Meters), 1.0e-12);
    assertEquals(2.0, config.getWheelRadius().in(Inches), 1.0e-12);
    assertEquals(6.75, config.getGearing());
    assertEquals(40.0, config.getStatorCurrentLimit().in(Amps));
    assertEquals(MotorThermalPreset.NEO, config.getMotorThermal());
    // The engine recognizes the motor, so its name and free speed are those of the preset.
    assertEquals(BrushlessMotorPreset.NEO, config.toImmutableConfig().driveMotorPreset());
  }

  @Test
  void everythingElseIsAsInTheBaseClass() {
    SwerveRobotSimConfig swerve = new SwerveRobotSimConfig();
    RobotSimConfig base =
        new RobotSimConfig()
            .withDriveMotor(swerve.getDriveMotor())
            .withStatorCurrentLimit(Amps.of(40.0));
    assertEquals(base.toImmutableConfig(), swerve.toImmutableConfig());
    assertEquals(base.getCanBus(), swerve.getCanBus());
    assertTrue(swerve.getRobotModel().isEmpty());
  }

  /** A setter without an override would end the chain with the type of the base class. */
  @Test
  void everySetterKeepsTheType() {
    List<Method> setters =
        Arrays.stream(RobotSimConfig.class.getDeclaredMethods())
            .filter(method -> method.getName().startsWith("with"))
            .toList();
    assertTrue(setters.size() > 10, "found " + setters);
    for (Method setter : setters) {
      assertTrue(
          Arrays.stream(SwerveRobotSimConfig.class.getDeclaredMethods())
              .anyMatch(
                  method ->
                      method.getName().equals(setter.getName())
                          && Arrays.equals(method.getParameterTypes(), setter.getParameterTypes())
                          && method.getReturnType() == SwerveRobotSimConfig.class),
          setter + " is not overridden");
    }
  }

  @Test
  void settersChangeTheValueAndCheckIt() {
    SwerveRobotSimConfig config = new SwerveRobotSimConfig();
    assertSame(config, config.withMass(Kilograms.of(48.0)).withGearing(5.9));
    assertEquals(48.0, config.toImmutableConfig().chassisMassKilograms());
    assertEquals(5.9, config.toImmutableConfig().driveGearRatio());
    assertThrows(RobotSimConfigurationException.class, () -> config.withMass(Kilograms.of(0.0)));
    assertEquals(48.0, config.getMass().in(Kilograms));
  }

  private static double distanceInHalfASecond(final RobotSimConfig config) {
    try (SimWorld world = new SimWorld(new SimWorldConfig(config).withHeadless(true))) {
      double start = world.getSimPose().getX();
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(4.0, 0.0, 0.0));
      for (int i = 0; i < 25; i++) {
        world.simIterate();
      }
      return world.getSimPose().getX() - start;
    }
  }

  @Test
  void theWorldDrivesWithTheWeakerMotor() {
    double neo = distanceInHalfASecond(new SwerveRobotSimConfig());
    double kraken = distanceInHalfASecond(new RobotSimConfig());
    assertTrue(neo > 0.1, "NEO robot drove " + neo + " m");
    assertTrue(neo < 0.9 * kraken, "NEO " + neo + " m, Kraken " + kraken + " m");
  }
}
