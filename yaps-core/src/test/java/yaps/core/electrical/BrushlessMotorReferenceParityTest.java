// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.lang.reflect.Field;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import org.junit.jupiter.api.Test;

/** Verifies motor presets against WPILib and checks that free-running losses become heat. */
final class BrushlessMotorReferenceParityTest {

  private static final double RELATIVE_TOLERANCE = 0.001;
  private static final double AMBIENT_CELSIUS = 25.0;
  private static final double DT_SECONDS = 0.001;

  /**
   * Factory arguments copied from WPILib {@code org.wpilib.math.system.DCMotor} at allwpilib commit
   * f1e1d73. Every motor there uses 12 V.
   */
  private record Reference(
      BrushlessMotorPreset preset,
      double stallTorqueNm,
      double stallCurrentAmps,
      double freeCurrentAmps,
      double freeSpeedRpm) {}

  private static final List<Reference> REFERENCES =
      List.of(
          new Reference(BrushlessMotorPreset.KRAKEN_X60_TRAPEZOIDAL, 7.157, 374.4, 2.0, 6065.0),
          new Reference(BrushlessMotorPreset.KRAKEN_X60_FOC, 9.362, 476.1, 2.0, 5785.0),
          new Reference(BrushlessMotorPreset.KRAKEN_X44_TRAPEZOIDAL, 4.113, 279.1, 2.0, 7758.0),
          new Reference(BrushlessMotorPreset.KRAKEN_X44_FOC, 5.011, 329.2, 2.0, 7368.0),
          new Reference(BrushlessMotorPreset.MINION, 3.173, 211.6, 2.0, 7704.0),
          new Reference(BrushlessMotorPreset.NEO_VORTEX, 3.60, 211.0, 3.6, 6784.0),
          new Reference(BrushlessMotorPreset.NEO, 2.6, 105.0, 1.8, 5676.0),
          new Reference(BrushlessMotorPreset.NEO_2, 3.75, 150.0, 1.8, 5676.0),
          new Reference(BrushlessMotorPreset.FALCON_500_TRAPEZOIDAL, 4.69, 257.0, 1.5, 6380.0),
          new Reference(BrushlessMotorPreset.FALCON_500_FOC, 5.84, 304.0, 1.5, 6080.0));

  private static void assertClose(final double expected, final double actual, final String label) {
    assertEquals(expected, actual, Math.abs(expected) * RELATIVE_TOLERANCE, label);
  }

  @Test
  void everyPresetHasAReference() throws IllegalAccessException {
    Set<BrushlessMotorPreset> covered = new HashSet<>();
    REFERENCES.forEach(reference -> covered.add(reference.preset()));
    for (Field field : BrushlessMotorPreset.class.getFields()) {
      if (field.getType() == BrushlessMotorPreset.class) {
        assertTrue(covered.contains(field.get(null)), field.getName() + " has no reference");
      }
    }
  }

  @Test
  void electricalConstantsMatchWpilib() {
    for (Reference reference : REFERENCES) {
      BrushlessMotorPreset preset = reference.preset();
      String name = preset.name();
      double resistance = 12.0 / reference.stallCurrentAmps();
      double freeSpeed = Math.toRadians(reference.freeSpeedRpm() * 6.0);
      assertClose(12.0, preset.nominalVoltageVolts(), name + " voltage");
      assertClose(reference.stallTorqueNm(), preset.stallTorqueNm(), name + " stall torque");
      assertClose(reference.stallCurrentAmps(), preset.stallCurrentAmps(), name + " stall current");
      assertClose(reference.freeCurrentAmps(), preset.freeCurrentAmps(), name + " free current");
      assertClose(freeSpeed, preset.freeSpeedRadPerSec(), name + " free speed");
      assertClose(resistance, preset.nominalResistanceOhms(), name + " R");
      assertClose(
          reference.stallTorqueNm() / reference.stallCurrentAmps(),
          preset.torqueConstantNmPerAmp(),
          name + " Kt");
      assertClose(
          freeSpeed / (12.0 - resistance * reference.freeCurrentAmps()),
          preset.kvRadPerSecPerVolt(),
          name + " Kv");
    }
  }

  @Test
  void noLoadInputPowerBecomesHeatForEveryMotorInBothDirections() {
    for (Reference reference : REFERENCES) {
      BrushlessMotorPreset preset = reference.preset();
      for (double direction : new double[] {1.0, -1.0}) {
        BrushlessMotorThermalModel motor =
            new BrushlessMotorThermalModel(preset, 80.0, 60.0, AMBIENT_CELSIUS);
        MotorElectricalState state = new MotorElectricalState();
        double inputJoules = 0.0;
        double toAmbientJoules = 0.0;
        double housing = AMBIENT_CELSIUS;
        for (int i = 0; i < 20_000; i++) {
          toAmbientJoules +=
              (housing - AMBIENT_CELSIUS) / preset.housingToAmbientOhmsThermal() * DT_SECONDS;
          motor.stepVoltage(
              12.0 * direction, 12.0, direction * preset.freeSpeedRadPerSec(), DT_SECONDS, state);
          inputJoules += state.appliedVoltageVolts() * state.statorCurrentAmps() * DT_SECONDS;
          housing = state.housingTemperatureCelsius();
        }
        double storedJoules =
            preset.windingThermalCapJPerK() * (state.windingTemperatureCelsius() - AMBIENT_CELSIUS)
                + preset.housingThermalCapJPerK() * (housing - AMBIENT_CELSIUS);
        // The datasheet no-load point draws 12 V times the free current and delivers no torque.
        assertEquals(12.0 * preset.freeCurrentAmps() * 20.0, inputJoules, inputJoules * 0.01);
        assertEquals(0.0, state.shaftTorqueNm(), 0.001 * preset.stallTorqueNm());
        assertEquals(inputJoules, storedJoules + toAmbientJoules, inputJoules * 0.002);
        assertTrue(housing > state.windingTemperatureCelsius(), preset.name());
      }
    }
  }

  @Test
  void stalledMotorHasNoFreeRunningLoss() {
    BrushlessMotorPreset preset = BrushlessMotorPreset.KRAKEN_X60_FOC;
    BrushlessMotorThermalModel motor =
        new BrushlessMotorThermalModel(preset, 80.0, 60.0, AMBIENT_CELSIUS);
    MotorElectricalState state = new MotorElectricalState();
    motor.stepTorqueCurrentFoc(40.0, 12.0, 0.0, DT_SECONDS, state);
    assertEquals(AMBIENT_CELSIUS, state.housingTemperatureCelsius(), 1.0e-12);
    assertTrue(state.windingTemperatureCelsius() > AMBIENT_CELSIUS);
  }
}
