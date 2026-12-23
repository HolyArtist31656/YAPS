// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import java.util.List;
import java.util.Map;
import java.util.Objects;
import org.wpilib.math.system.DCMotor;

/**
 * How fast a motor heats up and cools down. WPILib's {@link DCMotor} has no thermal data.
 *
 * <p>All values are engineering estimates, as described in {@link BrushlessMotorPreset}. Treat
 * winding temperatures as indicative.
 *
 * @param name descriptive identifier
 * @param windingThermalCapJPerK copper winding thermal capacitance in J/K
 * @param housingThermalCapJPerK aluminum housing thermal capacitance in J/K
 * @param windingToHousingOhmsThermal thermal resistance from winding to housing in K/W
 * @param housingToAmbientOhmsThermal thermal resistance from housing to ambient air in K/W
 */
public record MotorThermalPreset(
    String name,
    double windingThermalCapJPerK,
    double housingThermalCapJPerK,
    double windingToHousingOhmsThermal,
    double housingToAmbientOhmsThermal) {

  /** Kraken X60. */
  public static final MotorThermalPreset KRAKEN_X60 =
      of("kraken_x60", BrushlessMotorPreset.KRAKEN_X60_FOC);

  /** Kraken X44. The CTRE Minion uses it too, as a placeholder of similar size. */
  public static final MotorThermalPreset KRAKEN_X44 =
      of("kraken_x44", BrushlessMotorPreset.KRAKEN_X44_FOC);

  /** NEO Vortex. */
  public static final MotorThermalPreset NEO_VORTEX =
      of("neo_vortex", BrushlessMotorPreset.NEO_VORTEX);

  /** NEO 1.1 and NEO 2.0. */
  public static final MotorThermalPreset NEO = of("neo", BrushlessMotorPreset.NEO);

  /** Falcon 500. */
  public static final MotorThermalPreset FALCON_500 =
      of("falcon_500", BrushlessMotorPreset.FALCON_500_FOC);

  private static final List<Map.Entry<BrushlessMotorPreset, MotorThermalPreset>> BY_MOTOR =
      List.of(
          Map.entry(BrushlessMotorPreset.KRAKEN_X60_FOC, KRAKEN_X60),
          Map.entry(BrushlessMotorPreset.KRAKEN_X60_TRAPEZOIDAL, KRAKEN_X60),
          Map.entry(BrushlessMotorPreset.KRAKEN_X44_FOC, KRAKEN_X44),
          Map.entry(BrushlessMotorPreset.KRAKEN_X44_TRAPEZOIDAL, KRAKEN_X44),
          Map.entry(BrushlessMotorPreset.MINION, KRAKEN_X44),
          Map.entry(BrushlessMotorPreset.NEO_VORTEX, NEO_VORTEX),
          Map.entry(BrushlessMotorPreset.NEO, NEO),
          Map.entry(BrushlessMotorPreset.NEO_2, NEO),
          Map.entry(BrushlessMotorPreset.FALCON_500_FOC, FALCON_500),
          Map.entry(BrushlessMotorPreset.FALCON_500_TRAPEZOIDAL, FALCON_500));

  /** Validates all values fail-closed. */
  public MotorThermalPreset {
    Objects.requireNonNull(name, "name");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    requirePositive("windingThermalCapJPerK", windingThermalCapJPerK);
    requirePositive("housingThermalCapJPerK", housingThermalCapJPerK);
    requirePositive("windingToHousingOhmsThermal", windingToHousingOhmsThermal);
    requirePositive("housingToAmbientOhmsThermal", housingToAmbientOhmsThermal);
  }

  /**
   * Returns the preset of the known motor whose stall torque is closest to that of {@code motor}.
   *
   * <p>Every motor YAPS knows has a different stall torque, so {@code DCMotor.getKrakenX60Foc(1)}
   * gives {@link #KRAKEN_X60}. For any other motor the result is a guess from its size.
   *
   * @param motor motor to look up
   * @return closest thermal preset
   */
  public static MotorThermalPreset closestTo(final DCMotor motor) {
    double stallTorque = Objects.requireNonNull(motor, "motor").stallTorque;
    MotorThermalPreset closest = KRAKEN_X60;
    double smallest = Double.POSITIVE_INFINITY;
    for (var entry : BY_MOTOR) {
      double distance = Math.abs(entry.getKey().stallTorqueNm() - stallTorque);
      if (distance < smallest) {
        smallest = distance;
        closest = entry.getValue();
      }
    }
    return closest;
  }

  private static MotorThermalPreset of(final String name, final BrushlessMotorPreset motor) {
    return new MotorThermalPreset(
        name,
        motor.windingThermalCapJPerK(),
        motor.housingThermalCapJPerK(),
        motor.windingToHousingOhmsThermal(),
        motor.housingToAmbientOhmsThermal());
  }

  private static void requirePositive(final String field, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(field + " must be finite and positive");
    }
  }
}
