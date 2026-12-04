// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

/**
 * Standard FRC American Wire Gauge (AWG) copper conductor resistance table at 20 degrees Celsius
 * with linear copper thermal resistivity scaling.
 */
public enum WireGauge {
  /** 6 AWG main battery-to-PDH feed (1.296 mOhm/m at 20 C). */
  AWG_6(0.001296),
  /** 10 AWG high-current 40 A drive/shooter branch (3.277 mOhm/m at 20 C). */
  AWG_10(0.003277),
  /** 12 AWG standard 30-40 A branch (5.210 mOhm/m at 20 C). */
  AWG_12(0.005210),
  /** 14 AWG 20-30 A auxiliary branch (8.284 mOhm/m at 20 C). */
  AWG_14(0.008284),
  /** 18 AWG 10 A controller/sensor feed (20.95 mOhm/m at 20 C). */
  AWG_18(0.020950);

  private static final double COPPER_TEMP_COEFF_PER_C = 0.00393;
  private static final double REFERENCE_TEMP_C = 20.0;

  private final double ohmsPerMeterAt20C;

  WireGauge(final double ohmsPerMeterAt20C) {
    this.ohmsPerMeterAt20C = ohmsPerMeterAt20C;
  }

  /**
   * Computes round-trip (2x one-way length) conductor resistance in ohms at the given temperature.
   *
   * @param oneWayLengthMeters physical one-way wire run length in meters
   * @param temperatureCelsius conductor temperature in degrees Celsius
   * @return round-trip resistance in ohms
   */
  public double roundTripOhms(final double oneWayLengthMeters, final double temperatureCelsius) {
    if (!Double.isFinite(oneWayLengthMeters)
        || oneWayLengthMeters < 0.0
        || !Double.isFinite(temperatureCelsius)) {
      throw new IllegalArgumentException("Wire length and temperature must be finite");
    }
    final double tempScale =
        1.0 + COPPER_TEMP_COEFF_PER_C * (temperatureCelsius - REFERENCE_TEMP_C);
    return 2.0 * oneWayLengthMeters * ohmsPerMeterAt20C * StrictMath.max(0.1, tempScale);
  }
}
