// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Datasheet-anchored verification tests for MK ES17-12 2-RC Peukert battery sag, AWG wire drop, SAE
 * J553 thermal circuit breakers, and brushless FOC motor buck-converter thermal models.
 */
public final class ElectricalSystemPhysicsTest {

  @Test
  void batteryExhibitsInstantOhmicSagPolarizationRecoveryAndBrownout() {
    final LeadAcidBatteryModel battery = LeadAcidBatteryModel.freshCompetitionPack();
    final double restingOcv = battery.openCircuitVoltageVolts();
    assertEquals(12.65, restingOcv, 1e-6);

    // 200 A swerve punch drops terminal voltage immediately by ~3.2 V (200 A * 16 mOhm).
    final double saggedVolts = battery.step(200.0, 0.001);
    assertEquals(restingOcv - 3.2, saggedVolts, 0.05);
    assertFalse(battery.isBrownedOut());

    // Sustained 200 A draw builds polarization droop; unloading lets voltage rebound.
    for (int i = 0; i < 1000; i++) {
      battery.step(200.0, 0.001);
    }
    final double afterOneSecLoad = battery.terminalVoltageVolts();
    assertTrue(afterOneSecLoad < saggedVolts - 0.3);

    for (int i = 0; i < 5000; i++) {
      battery.step(0.0, 0.001);
    }
    assertTrue(battery.terminalVoltageVolts() > afterOneSecLoad + 3.0);

    // Severe overload triggers 6.3 V brownout detection.
    battery.step(450.0, 0.001);
    assertTrue(battery.isBrownedOut());
  }

  @Test
  void thermalCircuitBreakerMatchesSaeJ553TripBandsAndResetModes() {
    final ThermalCircuitBreaker branch40A = ThermalCircuitBreaker.branchBreaker(40.0);

    // 100% rated current holds continuously for 60 s without tripping.
    for (int i = 0; i < 60_000; i++) {
      assertTrue(branch40A.step(40.0, 0.001));
    }
    assertFalse(branch40A.isTripped());

    // 200% rated current (80 A) trips inside SAE J553 band [1.5, 3.9] s.
    final ThermalCircuitBreaker trip200 = ThermalCircuitBreaker.branchBreaker(40.0);
    double tripTime200 = -1.0;
    for (int i = 1; i <= 10_000; i++) {
      if (!trip200.step(80.0, 0.001)) {
        tripTime200 = i * 0.001;
        break;
      }
    }
    assertTrue(tripTime200 >= 1.5 && tripTime200 <= 3.9, "200% trip time was " + tripTime200);

    // 300% rated current (120 A) trips inside SAE J553 band [0.5, 1.1] s.
    final ThermalCircuitBreaker trip300 = ThermalCircuitBreaker.branchBreaker(40.0);
    double tripTime300 = -1.0;
    for (int i = 1; i <= 5_000; i++) {
      if (!trip300.step(120.0, 0.001)) {
        tripTime300 = i * 0.001;
        break;
      }
    }
    assertTrue(tripTime300 >= 0.5 && tripTime300 <= 1.1, "300% trip time was " + tripTime300);

    // Type I branch breaker auto-resets after cooling; 120 A main breaker stays latched open.
    for (int i = 0; i < 15_000; i++) {
      trip300.step(0.0, 0.001);
    }
    assertFalse(trip300.isTripped());

    final ThermalCircuitBreaker main120 = ThermalCircuitBreaker.mainBreaker();
    for (int i = 0; i < 3_000; i++) {
      main120.step(360.0, 0.001);
    }
    assertTrue(main120.isTripped());
    for (int i = 0; i < 20_000; i++) {
      main120.step(0.0, 0.001);
    }
    assertTrue(main120.isTripped());
    main120.manualReset();
    assertFalse(main120.isTripped());
  }

  @Test
  void krakenFocEnforcesBuckSupplyLimitAndThermalDerating() {
    final BrushlessMotorThermalModel motor =
        new BrushlessMotorThermalModel(BrushlessMotorPreset.KRAKEN_X60_FOC, 120.0, 40.0, 25.0);
    final MotorElectricalState state = new MotorElectricalState();

    // At stall, 120 A stator current draws far less than 40 A from a 12 V bus (buck conversion).
    motor.stepTorqueCurrentFoc(120.0, 12.0, 0.0, 0.001, state);
    assertEquals(120.0, state.statorCurrentAmps(), 1e-6);
    assertTrue(state.supplyCurrentAmps() < 40.0);
    assertEquals(
        120.0 * BrushlessMotorPreset.KRAKEN_X60_FOC.torqueConstantNmPerAmp(),
        state.shaftTorqueNm(),
        1e-6);

    // At high speed (300 rad/s), supply current limit caps stator draw cleanly to <= 40 A supply.
    motor.stepTorqueCurrentFoc(120.0, 12.0, 300.0, 0.001, state);
    assertTrue(state.supplyCurrentAmps() <= 40.05);
    assertTrue(state.statorCurrentAmps() < 120.0);

    // Sustained stall heats windings above 95 C and activates thermal derating.
    final BrushlessMotorThermalModel hotMotor =
        new BrushlessMotorThermalModel(BrushlessMotorPreset.KRAKEN_X60_FOC, 150.0, 100.0, 25.0);
    for (int i = 0; i < 15_000; i++) {
      hotMotor.stepTorqueCurrentFoc(150.0, 12.0, 0.0, 0.001, state);
    }
    assertTrue(state.windingTemperatureCelsius() > 95.0);
    assertTrue(state.isThermallyDerated());
    assertTrue(state.statorCurrentAmps() < 150.0);
  }

  @Test
  void wireGaugeComputesExpectedRoundTripResistance() {
    assertEquals(0.01042, WireGauge.AWG_12.roundTripOhms(1.0, 20.0), 1e-6);
    assertTrue(
        WireGauge.AWG_12.roundTripOhms(1.0, 60.0) > WireGauge.AWG_12.roundTripOhms(1.0, 20.0));
  }
}
