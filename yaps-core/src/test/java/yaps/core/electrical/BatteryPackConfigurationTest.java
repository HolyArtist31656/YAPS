// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.runtime.YapsWorld;

/** Verifies battery pack selection, effective resistance and its rise at low charge. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class BatteryPackConfigurationTest {

  private static final double LOAD_AMPS = 150.0;

  /** Voltage drop below open circuit per amp after a constant load, in ohms. */
  private static double effectiveResistance(
      final LeadAcidBatteryPreset pack, final double seconds) {
    LeadAcidBatteryModel battery = new LeadAcidBatteryModel(pack, 20.0);
    for (int i = 0; i < Math.round(seconds * 1000.0); i++) {
      battery.step(LOAD_AMPS, 0.001);
    }
    return (battery.openCircuitVoltageVolts() - battery.terminalVoltageVolts()) / LOAD_AMPS;
  }

  private static double minimumVoltage(final RobotSimulationConfig config) {
    try (YapsWorld world = YapsWorld.createHeadless(config)) {
      world.setDriveModuleVoltages(12.0, 12.0, 12.0, 12.0);
      double minimum = Double.POSITIVE_INFINITY;
      for (int tick = 0; tick < 50; tick++) {
        minimum = Math.min(minimum, world.stepRobotPeriod().batteryVoltageVolts());
      }
      return minimum;
    }
  }

  @Test
  void defaultPackHasRealisticTwoSecondResistance() {
    assertSame(
        LeadAcidBatteryPreset.COMPETITION, RobotSimulationConfig.builder().build().batteryPack());
    double ohms = effectiveResistance(LeadAcidBatteryPreset.COMPETITION, 2.0);
    assertTrue(ohms >= 0.016 && ohms <= 0.020, "Effective resistance was " + ohms);
  }

  @Test
  void configuredPackReachesTheWorld() {
    RobotSimulationConfig standard = RobotSimulationConfig.builder().build();
    RobotSimulationConfig aged =
        RobotSimulationConfig.builder().withBatteryPack(LeadAcidBatteryPreset.AGED).build();
    RobotSimulationConfig depleted =
        RobotSimulationConfig.builder()
            .withBatteryPack(LeadAcidBatteryPreset.COMPETITION.withInitialStateOfCharge(0.2))
            .build();
    double standardVolts = minimumVoltage(standard);
    assertTrue(minimumVoltage(aged) < standardVolts - 0.5);
    assertTrue(minimumVoltage(depleted) < standardVolts - 0.5);
  }

  @Test
  void resistanceRisesSteadilyAsChargeFalls() {
    LeadAcidBatteryPreset pack = LeadAcidBatteryPreset.COMPETITION;
    double full = effectiveResistance(pack, 0.5);
    double previous = full;
    for (double charge : new double[] {0.8, 0.6, 0.4, 0.2, 0.05}) {
      double ohms = effectiveResistance(pack.withInitialStateOfCharge(charge), 0.5);
      assertTrue(ohms > previous, "Resistance must rise, charge=" + charge);
      previous = ohms;
    }
    double half = effectiveResistance(pack.withInitialStateOfCharge(0.5), 0.5);
    assertEquals(1.125, half / full, 0.02);
    double empty = effectiveResistance(pack.withInitialStateOfCharge(0.0), 0.5);
    assertEquals(LeadAcidBatteryPreset.DEFAULT_EMPTY_RESISTANCE_MULTIPLIER, empty / full, 0.01);
  }

  @Test
  void chargeDependsOnAmpereHoursAndNotOnTheCurrent() {
    LeadAcidBatteryModel burst = new LeadAcidBatteryModel(LeadAcidBatteryPreset.COMPETITION, 20.0);
    LeadAcidBatteryModel gentle = new LeadAcidBatteryModel(LeadAcidBatteryPreset.COMPETITION, 20.0);
    for (int i = 0; i < 2_000; i++) {
      burst.step(280.0, 0.001);
    }
    for (int i = 0; i < 20_000; i++) {
      gentle.step(28.0, 0.001);
    }
    assertEquals(1.0 - 560.0 / (3600.0 * 18.0), burst.stateOfCharge(), 1e-9);
    assertEquals(burst.stateOfCharge(), gentle.stateOfCharge(), 1e-9);
  }

  /** Logged matches used about 5.2 Ah and ended at about 12.3 V after 30 s of rest. */
  @Test
  void restingVoltageAfterMatchStaysRealistic() {
    LeadAcidBatteryModel battery =
        new LeadAcidBatteryModel(LeadAcidBatteryPreset.COMPETITION, 20.0);
    for (int i = 0; i < 160_000; i++) {
      battery.step(i % 5_000 < 2_000 ? 280.0 : 10.0, 0.001);
    }
    for (int i = 0; i < 30_000; i++) {
      battery.step(2.0, 0.001);
    }
    double volts = battery.terminalVoltageVolts();
    assertTrue(volts > 12.1 && volts < 12.5, "Resting voltage was " + volts);
  }

  @Test
  void olderConstructorMatchesEquivalentPreset() {
    LeadAcidBatteryModel older =
        new LeadAcidBatteryModel(0.015, 0.005, 2.5, 0.001, 45.0, 1.0, 22.0);
    LeadAcidBatteryModel preset = new LeadAcidBatteryModel(LeadAcidBatteryPreset.COMPETITION, 22.0);
    for (int i = 0; i < 500; i++) {
      assertEquals(older.step(200.0, 0.01), preset.step(200.0, 0.01), 0.0);
    }
  }

  @Test
  void brownoutThresholdIsShared() {
    assertEquals(
        RobotSimulationConfig.DEFAULT_BROWNOUT_VOLTAGE_VOLTS,
        LeadAcidBatteryModel.DEFAULT_BROWNOUT_VOLTAGE_VOLTS,
        0.0);
    assertEquals(6.8, RobotSimulationConfig.DEFAULT_BROWNOUT_VOLTAGE_VOLTS, 0.0);
  }

  @Test
  void invalidPacksAreRejected() {
    LeadAcidBatteryPreset pack = LeadAcidBatteryPreset.COMPETITION;
    assertThrows(IllegalArgumentException.class, () -> pack.withInitialStateOfCharge(1.01));
    assertThrows(
        IllegalArgumentException.class,
        () -> new LeadAcidBatteryPreset("bad", 0.015, 0.008, 2.5, 0.012, 45.0, 1.0, 0.9));
  }
}
