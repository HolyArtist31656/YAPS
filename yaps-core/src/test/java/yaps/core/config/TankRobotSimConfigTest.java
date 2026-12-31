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
import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;

import java.lang.reflect.Method;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.drivetrain.TankDriveLayout;
import yaps.core.exceptions.RobotSimConfigurationException;

/** Verifies the defaults and the checks of {@link TankRobotSimConfig}. */
final class TankRobotSimConfigTest {

  @Test
  void startsWithTheDriveBaseOfTheKitbot() {
    TankRobotSimConfig config = new TankRobotSimConfig();
    assertEquals(550.0, config.getTrackWidth().in(Millimeters), 1.0e-9);
    assertEquals(3.0, config.getWheelRadius().in(Inches), 1.0e-9);
    assertEquals(8.45, config.getGearing());
    assertEquals(60.0, config.getStatorCurrentLimit().in(Amps));
    assertEquals(SwerveWheelPreset.ANDYMARK_HIGRIP, config.getWheel());
    TankDriveLayout layout = config.toDriveLayout();
    assertEquals(0.2225, layout.axleSpacingMeters(), 1.0e-12);
    assertEquals(0.00178, layout.centerDropMeters(), 1.0e-12);
    assertEquals(2, layout.motorsPerSide());
    assertEquals(34_000.0, layout.treadStiffnessNewtonsPerMeter(), 1.0e-9);
    assertTrue(config.getDriveAdapters().isEmpty());
  }

  @Test
  void theMotorIsTheCimOfWpilib() {
    var motor = new TankRobotSimConfig().getDriveMotor();
    assertEquals(12.0, motor.nominalVoltage);
    assertEquals(2.42, motor.stallTorque);
    assertEquals(133.0, motor.stallCurrent);
    assertEquals(2.7, motor.freeCurrent);
    assertEquals(5310.0, RadiansPerSecond.of(motor.freeSpeed).in(RPM), 1.0e-6);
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
          Arrays.stream(TankRobotSimConfig.class.getDeclaredMethods())
              .anyMatch(
                  method ->
                      method.getName().equals(setter.getName())
                          && Arrays.equals(method.getParameterTypes(), setter.getParameterTypes())
                          && method.getReturnType() == TankRobotSimConfig.class),
          setter + " is not overridden");
    }
  }

  @Test
  void settersReachTheLayout() {
    TankRobotSimConfig config = new TankRobotSimConfig();
    assertSame(
        config,
        config
            .withMass(Kilograms.of(42.0))
            .withAxleSpacing(Millimeters.of(300.0))
            .withCenterDrop(Millimeters.of(0.0))
            .withMotorsPerSide(1)
            .withTreadStiffness(50.0));
    assertEquals(new TankDriveLayout(0.3, 0.0, 1, 50_000.0), config.toDriveLayout());
  }

  @Test
  void wrongValuesAreRejectedAndChangeNothing() {
    TankRobotSimConfig config = new TankRobotSimConfig();
    TankDriveLayout before = config.toDriveLayout();
    for (double wrong : new double[] {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThrows(
          RobotSimConfigurationException.class,
          () -> config.withAxleSpacing(Millimeters.of(wrong)));
      assertThrows(RobotSimConfigurationException.class, () -> config.withTreadStiffness(wrong));
    }
    for (double wrong : new double[] {-1.0, Double.NaN}) {
      assertThrows(
          RobotSimConfigurationException.class, () -> config.withCenterDrop(Millimeters.of(wrong)));
    }
    assertThrows(RobotSimConfigurationException.class, () -> config.withMotorsPerSide(0));
    assertEquals(before, config.toDriveLayout());
  }
}
