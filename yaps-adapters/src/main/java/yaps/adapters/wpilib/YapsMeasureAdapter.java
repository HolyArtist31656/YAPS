// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.Objects;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

/**
 * WPILib 2027 {@code Measure} telemetry cache and unit-safe command adapter for {@link YapsWorld}.
 *
 * <p>The cache holds immutable {@code Measure} instances. {@link #updateFrom} creates a new
 * instance only for a value that changed since the last call, so a moving robot allocates a few
 * small objects per call.
 *
 * <p>All positions and velocities are Blue-origin, as in {@link YapsWorld}. They do not follow the
 * WPILib 2027 field frame.
 *
 * @deprecated {@link yaps.core.runtime.SimWorld} and {@link yaps.core.runtime.SimRobot} take and
 *     return WPILib units themselves.
 */
@Deprecated
public final class YapsMeasureAdapter {

  private double lastBatteryVolts = Double.NaN;
  private double lastSupplyAmps = Double.NaN;
  private double lastPeakTempCelsius = Double.NaN;
  private double lastRobotXMeters = Double.NaN;
  private double lastRobotYMeters = Double.NaN;
  private double lastRobotZMeters = Double.NaN;

  private Voltage batteryVoltage = Volts.zero();
  private Current supplyCurrent = Amps.zero();
  private Temperature peakMotorTemperature = Celsius.of(0.0);
  private Distance robotX = Meters.zero();
  private Distance robotY = Meters.zero();
  private Distance robotZ = Meters.zero();

  /** Creates a reusable WPILib 2027 measure adapter with change-guarded caching. */
  public YapsMeasureAdapter() {}

  /**
   * Updates cached WPILib {@code Measure} telemetry from {@code snapshot}, reusing existing
   * immutable instances whenever values are unchanged.
   *
   * @param snapshot latest simulation snapshot
   */
  public void updateFrom(final YapsWorldSnapshot snapshot) {
    Objects.requireNonNull(snapshot, "snapshot must not be null");
    double v = snapshot.batteryVoltageVolts();
    if (v != lastBatteryVolts) {
      lastBatteryVolts = v;
      batteryVoltage = Volts.of(v);
    }
    double a = snapshot.totalSupplyCurrentAmps();
    if (a != lastSupplyAmps) {
      lastSupplyAmps = a;
      supplyCurrent = Amps.of(a);
    }
    double t = snapshot.peakMotorWindingTempCelsius();
    if (t != lastPeakTempCelsius) {
      lastPeakTempCelsius = t;
      peakMotorTemperature = Celsius.of(t);
    }
    var pose = snapshot.robotPoseBlueOrigin();
    if (pose.xMeters() != lastRobotXMeters) {
      lastRobotXMeters = pose.xMeters();
      robotX = Meters.of(lastRobotXMeters);
    }
    if (pose.yMeters() != lastRobotYMeters) {
      lastRobotYMeters = pose.yMeters();
      robotY = Meters.of(lastRobotYMeters);
    }
    if (pose.zMeters() != lastRobotZMeters) {
      lastRobotZMeters = pose.zMeters();
      robotZ = Meters.of(lastRobotZMeters);
    }
  }

  /**
   * Returns the latest battery terminal voltage measure.
   *
   * @return battery voltage measure
   */
  public Voltage batteryVoltage() {
    return batteryVoltage;
  }

  /**
   * Returns the latest total DC supply current measure.
   *
   * @return supply current measure
   */
  public Current supplyCurrent() {
    return supplyCurrent;
  }

  /**
   * Returns the latest peak drive motor winding temperature measure.
   *
   * @return peak motor temperature measure
   */
  public Temperature peakMotorTemperature() {
    return peakMotorTemperature;
  }

  /**
   * Returns the latest Blue-origin robot X position measure.
   *
   * @return robot X distance
   */
  public Distance robotX() {
    return robotX;
  }

  /**
   * Returns the latest Blue-origin robot Y position measure.
   *
   * @return robot Y distance
   */
  public Distance robotY() {
    return robotY;
  }

  /**
   * Returns the latest Blue-origin robot Z position measure.
   *
   * @return robot Z distance
   */
  public Distance robotZ() {
    return robotZ;
  }

  /**
   * Commands a world-frame holonomic drive target using WPILib {@code Measure} types.
   *
   * @param world target YAPS simulation world
   * @param vx world-frame X linear velocity
   * @param vy world-frame Y linear velocity
   * @param omega world-frame yaw angular velocity
   */
  public static void setHolonomicDriveTarget(
      final YapsWorld world,
      final LinearVelocity vx,
      final LinearVelocity vy,
      final AngularVelocity omega) {
    Objects.requireNonNull(world, "world must not be null");
    Objects.requireNonNull(vx, "vx must not be null");
    Objects.requireNonNull(vy, "vy must not be null");
    Objects.requireNonNull(omega, "omega must not be null");
    world.setHolonomicDriveTarget(
        vx.in(MetersPerSecond), vy.in(MetersPerSecond), omega.in(RadiansPerSecond));
  }

  /**
   * Moves the primary robot to a 2D pose and keeps its current linear and angular velocity.
   *
   * @param world target YAPS simulation world
   * @param x world-frame X distance
   * @param y world-frame Y distance
   * @param yaw world-frame yaw angle
   */
  public static void setRobotPose(
      final YapsWorld world, final Distance x, final Distance y, final Angle yaw) {
    Objects.requireNonNull(world, "world must not be null");
    Objects.requireNonNull(x, "x must not be null");
    Objects.requireNonNull(y, "y must not be null");
    Objects.requireNonNull(yaw, "yaw must not be null");
    world.setRobotPose(x.in(Meters), y.in(Meters), yaw.in(Radians));
  }

  /**
   * Synchronizes the 3D robot pose from a WPILib {@link Pose3d}.
   *
   * @param world target YAPS simulation world
   * @param pose 3D robot pose in Blue-origin field coordinates
   * @param zeroVelocity {@code true} to stop the robot, {@code false} to keep its current linear
   *     and angular velocity
   */
  public static void setRobotPose(
      final YapsWorld world, final Pose3d pose, final boolean zeroVelocity) {
    Objects.requireNonNull(world, "world must not be null");
    Objects.requireNonNull(pose, "pose must not be null");
    world.setRobotPose(
        pose.getX(), pose.getY(), pose.getZ(), pose.getRotation().getZ(), zeroVelocity);
  }

  /**
   * Commands all four swerve drive module voltages using WPILib {@link Voltage} measures.
   *
   * @param world target YAPS simulation world
   * @param frontLeft front-left module voltage
   * @param frontRight front-right module voltage
   * @param backLeft back-left module voltage
   * @param backRight back-right module voltage
   */
  public static void setDriveModuleVoltages(
      final YapsWorld world,
      final Voltage frontLeft,
      final Voltage frontRight,
      final Voltage backLeft,
      final Voltage backRight) {
    Objects.requireNonNull(world, "world must not be null");
    Objects.requireNonNull(frontLeft, "frontLeft must not be null");
    Objects.requireNonNull(frontRight, "frontRight must not be null");
    Objects.requireNonNull(backLeft, "backLeft must not be null");
    Objects.requireNonNull(backRight, "backRight must not be null");
    world.setDriveModuleVoltages(
        frontLeft.in(Volts), frontRight.in(Volts), backLeft.in(Volts), backRight.in(Volts));
  }
}
