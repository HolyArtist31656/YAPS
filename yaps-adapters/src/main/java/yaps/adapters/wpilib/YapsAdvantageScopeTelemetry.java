// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.sensors.AdvantageScopePoseBridge;

/**
 * AdvantageScope v27+ native WPILib {@link Pose3d#struct} NT4 telemetry publisher for {@link
 * YapsWorldSnapshot}.
 */
public final class YapsAdvantageScopeTelemetry implements AutoCloseable {

  private final StructPublisher<Pose3d> robotPoseCenterPub;
  private final StructPublisher<Pose3d> robotPoseBluePub;
  private final StructArrayPublisher<Pose3d> projectilesPub;
  private final DoublePublisher batteryVoltsPub;
  private final DoublePublisher supplyCurrentPub;
  private final DoublePublisher peakMotorTempPub;
  private final IntegerPublisher activeContactsPub;
  private final BooleanPublisher mujocoNativePub;

  private YapsAdvantageScopeTelemetry(final NetworkTable table) {
    Objects.requireNonNull(table, "table must not be null");
    this.robotPoseCenterPub = table.getStructTopic("RobotPose", Pose3d.struct).publish();
    this.robotPoseBluePub = table.getStructTopic("RobotPoseBlueOrigin", Pose3d.struct).publish();
    this.projectilesPub = table.getStructArrayTopic("Projectiles", Pose3d.struct).publish();
    this.batteryVoltsPub = table.getDoubleTopic("BatteryVoltageVolts").publish();
    this.supplyCurrentPub = table.getDoubleTopic("SupplyCurrentAmps").publish();
    this.peakMotorTempPub = table.getDoubleTopic("PeakMotorTempCelsius").publish();
    this.activeContactsPub = table.getIntegerTopic("ActiveContacts").publish();
    this.mujocoNativePub = table.getBooleanTopic("MujocoNativeActive").publish();
  }

  /**
   * Creates an AdvantageScope v27 struct telemetry publisher under the given NT4 table name.
   *
   * @param ntInstance NetworkTables instance
   * @param tableName root table name (typically {@code "YAPS"})
   * @return initialized telemetry publisher
   */
  public static YapsAdvantageScopeTelemetry create(
      final NetworkTableInstance ntInstance, final String tableName) {
    Objects.requireNonNull(ntInstance, "ntInstance must not be null");
    Objects.requireNonNull(tableName, "tableName must not be null");
    return new YapsAdvantageScopeTelemetry(ntInstance.getTable(tableName));
  }

  /**
   * Creates an AdvantageScope v27 struct telemetry publisher on an existing {@link NetworkTable}.
   *
   * @param table target NetworkTable
   * @return initialized telemetry publisher
   */
  public static YapsAdvantageScopeTelemetry create(final NetworkTable table) {
    return new YapsAdvantageScopeTelemetry(table);
  }

  /**
   * Publishes all robot pose structs, projectile pose structs, and electrical/contact telemetry
   * from a single simulation snapshot.
   *
   * @param snapshot immutable world snapshot
   */
  public void publish(final YapsWorldSnapshot snapshot) {
    Objects.requireNonNull(snapshot, "snapshot must not be null");
    robotPoseCenterPub.set(toCenterOriginPose3d(snapshot));
    robotPoseBluePub.set(toBlueOriginPose3d(snapshot));
    projectilesPub.set(toProjectilePoses3d(snapshot));
    batteryVoltsPub.set(snapshot.batteryVoltageVolts());
    supplyCurrentPub.set(snapshot.totalSupplyCurrentAmps());
    peakMotorTempPub.set(snapshot.peakMotorWindingTempCelsius());
    activeContactsPub.set(snapshot.activeContactCount());
    mujocoNativePub.set(snapshot.mujocoNativeActive());
  }

  /**
   * Converts a {@link AdvantageScopePoseBridge.TelemetryPose} to a WPILib {@link Pose3d}.
   *
   * @param pose YAPS telemetry pose
   * @return equivalent WPILib {@link Pose3d}
   */
  public static Pose3d toPose3d(final AdvantageScopePoseBridge.TelemetryPose pose) {
    Objects.requireNonNull(pose, "pose must not be null");
    return new Pose3d(
        new Translation3d(pose.xMeters(), pose.yMeters(), pose.zMeters()),
        new Rotation3d(new Quaternion(pose.qw(), pose.qx(), pose.qy(), pose.qz())));
  }

  /**
   * Converts the Center-origin robot pose in {@code snapshot} to a WPILib {@link Pose3d}.
   *
   * @param snapshot simulation snapshot
   * @return Center-origin {@link Pose3d}
   */
  public static Pose3d toCenterOriginPose3d(final YapsWorldSnapshot snapshot) {
    Objects.requireNonNull(snapshot, "snapshot must not be null");
    return toPose3d(snapshot.robotPoseCenterOrigin());
  }

  /**
   * Converts the Blue-origin robot pose in {@code snapshot} to a WPILib {@link Pose3d}.
   *
   * @param snapshot simulation snapshot
   * @return Blue-origin {@link Pose3d}
   */
  public static Pose3d toBlueOriginPose3d(final YapsWorldSnapshot snapshot) {
    Objects.requireNonNull(snapshot, "snapshot must not be null");
    return toPose3d(snapshot.robotPoseBlueOrigin());
  }

  /**
   * Converts all in-flight projectiles in {@code snapshot} to a WPILib {@link Pose3d} array.
   *
   * @param snapshot simulation snapshot
   * @return array of projectile 3D poses
   */
  public static Pose3d[] toProjectilePoses3d(final YapsWorldSnapshot snapshot) {
    Objects.requireNonNull(snapshot, "snapshot must not be null");
    List<ProjectileAerodynamicsModel.ProjectileFlightState> items = snapshot.activeProjectiles();
    Pose3d[] poses = new Pose3d[items.size()];
    Rotation3d identity = new Rotation3d();
    for (int i = 0; i < items.size(); i++) {
      var pos = items.get(i).positionMeters();
      poses[i] = new Pose3d(new Translation3d(pos.x(), pos.y(), pos.z()), identity);
    }
    return poses;
  }

  @Override
  public void close() {
    robotPoseCenterPub.close();
    robotPoseBluePub.close();
    projectilesPub.close();
    batteryVoltsPub.close();
    supplyCurrentPub.close();
    peakMotorTempPub.close();
    activeContactsPub.close();
    mujocoNativePub.close();
  }
}
