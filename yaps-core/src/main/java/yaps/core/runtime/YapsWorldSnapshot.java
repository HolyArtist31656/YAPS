// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.List;
import java.util.Objects;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.sensors.AdvantageScopePoseBridge;
import yaps.core.sensors.BodyFrameImuModel;

/**
 * Immutable per-tick telemetry snapshot produced by {@link YapsWorld#stepRobotPeriod()}.
 *
 * @param simulatedTimeSeconds elapsed deterministic simulation time in seconds
 * @param batteryVoltageVolts terminal battery voltage after 2-RC Peukert sag
 * @param totalSupplyCurrentAmps battery current in amps, negative when braking returns more than
 *     the robot uses
 * @param peakMotorWindingTempCelsius hottest drive motor winding temperature in Celsius
 * @param imuSample 3D body-frame IMU specific force and angular velocity reading
 * @param robotPoseBlueOrigin robot 3D pose in Blue-origin NWU field coordinates
 * @param robotPoseCenterOrigin robot 3D pose in AdvantageScope Center-origin coordinates
 * @param activeProjectiles immutable list of in-flight 3D projectile states
 * @param activeContactCount number of active MuJoCo contacts (0 in headless JVM mode)
 * @param mujocoNativeActive whether the native MuJoCo 4.1.0 FFM bridge is active
 */
public record YapsWorldSnapshot(
    double simulatedTimeSeconds,
    double batteryVoltageVolts,
    double totalSupplyCurrentAmps,
    double peakMotorWindingTempCelsius,
    BodyFrameImuModel.ImuSample imuSample,
    AdvantageScopePoseBridge.TelemetryPose robotPoseBlueOrigin,
    AdvantageScopePoseBridge.TelemetryPose robotPoseCenterOrigin,
    List<ProjectileAerodynamicsModel.ProjectileFlightState> activeProjectiles,
    int activeContactCount,
    boolean mujocoNativeActive) {

  /** Validates non-null sub-records and defensively copies active projectiles. */
  public YapsWorldSnapshot {
    Objects.requireNonNull(imuSample, "imuSample must not be null");
    Objects.requireNonNull(robotPoseBlueOrigin, "robotPoseBlueOrigin must not be null");
    Objects.requireNonNull(robotPoseCenterOrigin, "robotPoseCenterOrigin must not be null");
    Objects.requireNonNull(activeProjectiles, "activeProjectiles must not be null");
    activeProjectiles = List.copyOf(activeProjectiles);
  }

  /**
   * Returns the 7-element AdvantageScope double array {@code [x, y, z, qw, qx, qy, qz]} relative to
   * field center.
   *
   * @return 7-element double array for NT4 or wpilog publishing
   */
  public double[] advantageScopeCenterPoseArray() {
    return robotPoseCenterOrigin.toDoubleArray();
  }
}
