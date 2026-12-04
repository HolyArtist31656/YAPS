// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import java.util.Objects;

/**
 * Noise, bias, and mounting characteristics for a 6-axis FRC inertial measurement unit.
 *
 * @param name descriptive preset identifier
 * @param gyroNoiseDensityRadPerSecSqrtHz gyroscope white noise density in rad/s/sqrt(Hz)
 * @param gyroBiasInstabilityRadPerSec random-walk bias instability in rad/s
 * @param accelNoiseDensityMpsSqSqrtHz accelerometer white noise density in m/s^2/sqrt(Hz)
 * @param sampleRateHz nominal IMU internal sample rate in Hz
 */
public record BodyFrameImuPreset(
    String name,
    double gyroNoiseDensityRadPerSecSqrtHz,
    double gyroBiasInstabilityRadPerSec,
    double accelNoiseDensityMpsSqSqrtHz,
    double sampleRateHz) {

  /** CTRE Pigeon 2.0 preset calibrated from vendor datasheet specifications. */
  public static final BodyFrameImuPreset PIGEON_TWO =
      new BodyFrameImuPreset("pigeon_two", 1.75e-4, 4.85e-5, 1.5e-3, 250.0);

  /** Kauai Labs navX-MXP preset calibrated from vendor datasheet specifications. */
  public static final BodyFrameImuPreset NAVX_MXP =
      new BodyFrameImuPreset("navx_mxp", 3.5e-4, 1.2e-4, 3.0e-3, 200.0);

  /** WPILib SystemCore onboard 6-axis IMU preset. */
  public static final BodyFrameImuPreset SYSTEMCORE_IMU =
      new BodyFrameImuPreset("systemcore_imu", 2.0e-4, 6.0e-5, 1.8e-3, 250.0);

  /** Validates physical positivity and finiteness bounds for all IMU parameters. */
  public BodyFrameImuPreset {
    Objects.requireNonNull(name, "name must not be null");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    requireNonNegativeFinite(gyroNoiseDensityRadPerSecSqrtHz, "gyroNoiseDensityRadPerSecSqrtHz");
    requireNonNegativeFinite(gyroBiasInstabilityRadPerSec, "gyroBiasInstabilityRadPerSec");
    requireNonNegativeFinite(accelNoiseDensityMpsSqSqrtHz, "accelNoiseDensityMpsSqSqrtHz");
    if (!Double.isFinite(sampleRateHz) || sampleRateHz <= 0.0) {
      throw new IllegalArgumentException("sampleRateHz must be finite and > 0");
    }
  }

  private static void requireNonNegativeFinite(final double value, final String fieldName) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(fieldName + " must be finite and >= 0");
    }
  }
}
