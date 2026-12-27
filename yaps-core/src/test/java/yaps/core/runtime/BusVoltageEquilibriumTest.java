// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import java.nio.file.Files;
import java.util.List;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Voltage;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.electrical.LeadAcidBatteryPreset;
import yaps.core.nativebridge.NativeLibraryTestSupport;

/** Verifies 1 kHz DC-bus Kirchhoff Current Law equilibrium under stiff motor loads. */
@SuppressWarnings("deprecation") // Steps inner 1 kHz YapsWorld.
final class BusVoltageEquilibriumTest {

  private static final long SEED = 0x59415053_0070L;
  private static final double KCL_TOLERANCE_VOLTS = 1.0e-9;

  private static SimWorld openWorld(final RobotSimConfig robot, final boolean live) {
    SimWorldConfig base = new SimWorldConfig(robot).withSeasonField("rebuilt");
    if (live) {
      return new SimWorld(base.withNativeRequired(true));
    }
    return new SimWorld(base.withHeadless(true));
  }

  private static void checkCruisingCase(
      final double supplyAmps, final double brownoutVolts, final boolean live) {
    DCMotor motor = DCMotor.getKrakenX60Foc(1);
    RobotSimConfig robot =
        new RobotSimConfig()
            .withMass(Kilograms.of(56.0))
            .withBattery(LeadAcidBatteryPreset.FRESH)
            .withTrackWidth(Inches.of(27.0))
            .withWheel(SwerveWheelPreset.BILLET_SPIKE_TREAD)
            .withWheelRadius(Inches.of(2.0))
            .withDriveMotor(motor)
            .withGearing(6.98)
            .withStatorCurrentLimit(Amps.of(120.0))
            .withSupplyCurrentLimit(Amps.of(supplyAmps))
            .withBrownoutVoltage(Volts.of(brownoutVolts));
    Pose2d start = new Pose2d(-7.4, 3.5, Rotation2d.ZERO);
    Rotation2d ahead = Rotation2d.ZERO;
    try (SimWorld world = openWorld(robot, live)) {
      SimRobot bot = world.getRobot(0);
      world.setSimPose(start);
      for (int tick = 0; tick < 60; tick++) {
        double bus = world.getBatteryVoltage().in(Volts);
        double radPerSec = bot.getDriveRotorVelocity(0).in(RadiansPerSecond);
        double backEmf = radPerSec / motor.Kv;
        Voltage cmd = Volts.of(Math.min(bus, backEmf + 120.0 * motor.R));
        bot.setModuleInputs(cmd, cmd, cmd, cmd, ahead, ahead, ahead, ahead);
        world.simIterate();
      }
      YapsWorld engine = world.engine();
      double previousBus = world.getBatteryVoltage().in(Volts);
      for (int step = 1; step <= 6; step++) {
        engine.stepInnerSubstep(1.2 + step * 0.001);
        double applied = engine.lastAppliedBusVoltageVolts();
        double terminal = world.getBatteryVoltage().in(Volts);
        double supply = world.getSnapshot().totalSupplyCurrentAmps();
        assertEquals(terminal, applied, KCL_TOLERANCE_VOLTS);
        assertTrue(terminal > 9.5 && terminal < 13.0, "bus=" + terminal);
        assertTrue(Math.abs(terminal - previousBus) < 0.1, "flip=" + terminal);
        assertTrue(supply > 0.0, "supply=" + supply);
        previousBus = terminal;
      }
    }
  }

  @Test
  void fullThrottleKrakenX60FocSettlesWithoutSubstepOscillation() {
    checkCruisingCase(70.0, 6.8, false);
    checkCruisingCase(40.0, 6.8, false);
    checkCruisingCase(70.0, 0.0, false);
    if (Files.isRegularFile(NativeLibraryTestSupport.resolve())) {
      checkCruisingCase(70.0, 6.8, true);
      checkCruisingCase(40.0, 6.8, true);
      checkCruisingCase(70.0, 0.0, true);
    }
  }

  @Test
  void kirchhoffBusEquilibriumHoldsAcrossPresetsAndReversals() {
    LeadAcidBatteryPreset comp = LeadAcidBatteryPreset.COMPETITION;
    LeadAcidBatteryPreset fresh = LeadAcidBatteryPreset.FRESH;
    LeadAcidBatteryPreset aged = LeadAcidBatteryPreset.AGED;
    List<LeadAcidBatteryPreset> batteries = List.of(comp, fresh, aged);
    DCMotor x60Foc = DCMotor.getKrakenX60Foc(1);
    DCMotor x60 = DCMotor.getKrakenX60(1);
    DCMotor x44Foc = DCMotor.getKrakenX44Foc(1);
    DCMotor x44 = DCMotor.getKrakenX44(1);
    List<DCMotor> motors = List.of(x60Foc, x60, x44Foc, x44);
    SplittableRandom random = new SplittableRandom(SEED);
    Rotation2d ahead = Rotation2d.ZERO;

    for (int trial = 0; trial < 24; trial++) {
      LeadAcidBatteryPreset basePack = batteries.get(trial % batteries.size());
      double soc = random.nextDouble(0.25, 1.0);
      LeadAcidBatteryPreset pack = basePack.withInitialStateOfCharge(soc);
      DCMotor motor = motors.get((trial / batteries.size()) % motors.size());
      double statorLimit = random.nextDouble(60.0, 140.0);
      double supplyLimit = random.nextDouble(35.0, 80.0);
      double brownout = random.nextDouble(0.0, 7.0);
      RobotSimConfig robot =
          new RobotSimConfig()
              .withMass(Kilograms.of(52.0))
              .withBattery(pack)
              .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE)
              .withDriveMotor(motor)
              .withGearing(6.75)
              .withStatorCurrentLimit(Amps.of(statorLimit))
              .withSupplyCurrentLimit(Amps.of(supplyLimit))
              .withBrownoutVoltage(Volts.of(brownout));
      try (SimWorld world = openWorld(robot, false)) {
        SimRobot bot = world.getRobot(0);
        YapsWorld engine = world.engine();
        boolean closedLoop = (trial % 2) == 1;
        for (int step = 0; step < 80; step++) {
          if (step % 20 == 0) {
            double sign = (step / 20) % 2 == 0 ? 1.0 : -1.0;
            if (closedLoop) {
              double speed = sign * random.nextDouble(2.5, 4.8);
              engine.setHolonomicDriveTarget(speed, 0.0, 0.0);
            } else {
              Voltage cmd = Volts.of(sign * random.nextDouble(9.0, 14.0));
              bot.setModuleInputs(cmd, cmd, cmd, cmd, ahead, ahead, ahead, ahead);
            }
          }
          engine.stepInnerSubstep((step + 1) * 0.001);
          double applied = engine.lastAppliedBusVoltageVolts();
          double terminal = world.getBatteryVoltage().in(Volts);
          assertTrue(Double.isFinite(applied), "applied NaN");
          assertTrue(Double.isFinite(terminal), "terminal NaN");
          assertEquals(terminal, applied, KCL_TOLERANCE_VOLTS);
        }
      }
    }
  }
}
