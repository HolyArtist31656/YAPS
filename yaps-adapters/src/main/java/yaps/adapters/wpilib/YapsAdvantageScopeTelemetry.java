// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Pose3d;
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
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.sensors.AdvantageScopePoseBridge;

/**
 * AdvantageScope v27+ native WPILib {@link Pose3d#struct} NT4 telemetry publisher for {@link
 * YapsWorldSnapshot}.
 *
 * @deprecated Use {@code SimWorldConfig.withTelemetry(...)} and {@link
 *     yaps.core.runtime.SimWorld#updateTelemetry()}, or {@link yaps.wpilib.SimWorldTelemetry} for
 *     more control. The topic names are the same.
 */
@Deprecated
public final class YapsAdvantageScopeTelemetry implements AutoCloseable {
  private final StructPublisher<Pose3d> robotPoseCenterPub;
  private final StructPublisher<Pose3d> robotPoseBluePub;
  private final StructArrayPublisher<Pose3d> robotComponentPosesPub;
  private final StructArrayPublisher<Pose3d> projectilesPub;
  private final StructArrayPublisher<Pose3d> projectilesBluePub;
  private final StructArrayPublisher<Pose3d> robotPosesCenterPub;
  private final StructArrayPublisher<Pose3d> robotPosesBluePub;
  private final StructArrayPublisher<Pose3d> npcRobotPosesCenterPub;
  private final StructArrayPublisher<Pose3d> npcRobotPosesBluePub;
  private final StructArrayPublisher<Pose3d> gamePiecesCenterPub;
  private final StructArrayPublisher<Pose3d> gamePiecesBluePub;
  private final StructArrayPublisher<Pose3d> flexPanelsCenterPub;
  private final StructArrayPublisher<Pose3d> flexPanelsBluePub;
  private final DoublePublisher maxPerimFlexMmPub;
  private final DoublePublisher maxFunnelFlexDegPub;
  private final DoublePublisher batteryVoltsPub;
  private final DoublePublisher supplyCurrentPub;
  private final DoublePublisher peakMotorTempPub;
  private final IntegerPublisher activeContactsPub;
  private final BooleanPublisher mujocoNativePub;

  private boolean centerOriginOnly;
  private boolean blueOriginOnly;
  private int gamePiecePublishStride = 1;
  private int arenaPublishTick;

  private YapsAdvantageScopeTelemetry(final NetworkTable table) {
    Objects.requireNonNull(table, "table must not be null");
    this.robotPoseCenterPub = table.getStructTopic("RobotPose", Pose3d.struct).publish();
    this.robotPoseBluePub = table.getStructTopic("RobotPoseBlueOrigin", Pose3d.struct).publish();
    this.robotComponentPosesPub =
        table.getStructArrayTopic("RobotComponentPoses", Pose3d.struct).publish();
    this.projectilesPub = table.getStructArrayTopic("Projectiles", Pose3d.struct).publish();
    this.projectilesBluePub =
        table.getStructArrayTopic("ProjectilesBlueOrigin", Pose3d.struct).publish();
    this.robotPosesCenterPub = table.getStructArrayTopic("RobotPoses", Pose3d.struct).publish();
    this.robotPosesBluePub =
        table.getStructArrayTopic("RobotPosesBlueOrigin", Pose3d.struct).publish();
    this.npcRobotPosesCenterPub =
        table.getStructArrayTopic("NpcRobotPoses", Pose3d.struct).publish();
    this.npcRobotPosesBluePub =
        table.getStructArrayTopic("NpcRobotPosesBlueOrigin", Pose3d.struct).publish();
    this.gamePiecesCenterPub = table.getStructArrayTopic("GamePieces", Pose3d.struct).publish();
    this.gamePiecesBluePub =
        table.getStructArrayTopic("GamePiecesBlueOrigin", Pose3d.struct).publish();
    this.flexPanelsCenterPub =
        table.getStructArrayTopic("FlexingFieldPanels", Pose3d.struct).publish();
    this.flexPanelsBluePub =
        table.getStructArrayTopic("FlexingFieldPanelsBlueOrigin", Pose3d.struct).publish();
    this.maxPerimFlexMmPub = table.getDoubleTopic("MaxPerimeterFlexMm").publish();
    this.maxFunnelFlexDegPub = table.getDoubleTopic("MaxFunnelFlexDeg").publish();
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
   * Enables compact Blue-origin telemetry mode matching AdvantageScope v27's 2026 Field coordinate
   * frame (omitting duplicate Center-origin pose arrays and decimating {@code GamePiecesBlueOrigin}
   * by {@code gamePieceStride}) so full-match {@code .wpilog} files stay under 75 MB.
   *
   * @param gamePieceStride tick stride for publishing {@code GamePiecesBlueOrigin} ({@code >= 1})
   * @return this telemetry instance for chaining
   */
  public YapsAdvantageScopeTelemetry withBlueOriginCompact(final int gamePieceStride) {
    if (gamePieceStride < 1) {
      throw new IllegalArgumentException("gamePieceStride must be >= 1");
    }
    this.blueOriginOnly = true;
    this.centerOriginOnly = false;
    this.gamePiecePublishStride = gamePieceStride;
    return this;
  }

  /**
   * Enables compact Center-origin telemetry mode (omitting duplicate Blue-origin pose topics and
   * decimating large game-piece arrays by {@code gamePieceStride}).
   *
   * @param gamePieceStride tick stride for publishing {@code GamePieces} (must be {@code >= 1})
   * @return this telemetry instance for chaining
   */
  public YapsAdvantageScopeTelemetry withCenterOriginCompact(final int gamePieceStride) {
    if (gamePieceStride < 1) {
      throw new IllegalArgumentException("gamePieceStride must be >= 1");
    }
    this.centerOriginOnly = true;
    this.blueOriginOnly = false;
    this.gamePiecePublishStride = gamePieceStride;
    return this;
  }

  /**
   * Publishes all robot and component pose structs, projectile pose structs, and electrical/contact
   * telemetry from a single simulation snapshot.
   *
   * @param snapshot immutable world snapshot
   */
  public void publish(final YapsWorldSnapshot snapshot) {
    Objects.requireNonNull(snapshot, "snapshot must not be null");
    if (!blueOriginOnly) {
      robotPoseCenterPub.set(
          toFloorAlignedRobotPose3d(
              snapshot.robotPoseCenterOrigin(), snapshot.robotOriginHeightMeters()));
      projectilesPub.set(toCenterOriginProjectilePoses3d(snapshot));
    }
    if (!centerOriginOnly) {
      robotPoseBluePub.set(
          toFloorAlignedRobotPose3d(
              snapshot.robotPoseBlueOrigin(), snapshot.robotOriginHeightMeters()));
      projectilesBluePub.set(toProjectilePoses3d(snapshot));
    }
    robotComponentPosesPub.set(toRobotComponentPoses3d(snapshot));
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
    return Objects.requireNonNull(pose, "pose must not be null").toPose3d();
  }

  /**
   * Converts the raw Center-origin robot pose in {@code snapshot} to a WPILib {@link Pose3d}.
   *
   * <p>The height is that of the robot origin. On flat carpet it equals {@link
   * YapsWorldSnapshot#robotOriginHeightMeters()}, which is 0.150 m for the built-in chassis. Only
   * the poses sent by {@link #publish} and {@link #publishArena} are lowered by it to the floor.
   *
   * @param snapshot simulation snapshot
   * @return Center-origin {@link Pose3d}
   */
  public static Pose3d toCenterOriginPose3d(final YapsWorldSnapshot snapshot) {
    Objects.requireNonNull(snapshot, "snapshot must not be null");
    return toPose3d(snapshot.robotPoseCenterOrigin());
  }

  /**
   * Converts the raw Blue-origin robot pose in {@code snapshot} to a WPILib {@link Pose3d}.
   *
   * <p>The height is that of the robot origin. On flat carpet it equals {@link
   * YapsWorldSnapshot#robotOriginHeightMeters()}, which is 0.150 m for the built-in chassis. Only
   * the poses sent by {@link #publish} and {@link #publishArena} are lowered by it to the floor.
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

  /**
   * Converts the component poses of a custom robot to the poses that AdvantageScope expects for the
   * components of a robot model.
   *
   * <p>They are relative to the robot and measured from the floor, like the robot pose sent by
   * {@link #publish}. The order is that of {@link YapsWorld#componentBodyNames()}.
   *
   * @param snapshot simulation snapshot
   * @return one pose per component, none for the built-in chassis
   */
  public static Pose3d[] toRobotComponentPoses3d(final YapsWorldSnapshot snapshot) {
    Objects.requireNonNull(snapshot, "snapshot must not be null");
    // Raising the components by the height that the robot pose is lowered by keeps them in place.
    return toFloorAlignedRobotPose3dArray(
        snapshot.robotComponentPoses(), -snapshot.robotOriginHeightMeters());
  }

  /**
   * Publishes everything from {@link #publish}, plus all robots, game pieces and flexing field
   * panels of an arena.
   *
   * @param world arena world that produced {@code snapshot}
   * @param snapshot snapshot returned by the latest {@link YapsWorld#stepRobotPeriod()}
   */
  public void publishArena(final YapsWorld world, final YapsWorldSnapshot snapshot) {
    publish(snapshot);
    int tick = arenaPublishTick++;
    double originHeight = world.robotOriginHeightMeters();
    if (!blueOriginOnly) {
      var allCenter = world.allRobotPosesCenterOrigin();
      robotPosesCenterPub.set(toFloorAlignedRobotPose3dArray(allCenter, originHeight));
      npcRobotPosesCenterPub.set(
          toFloorAlignedRobotPose3dArray(
              allCenter.size() > 1 ? allCenter.subList(1, allCenter.size()) : List.of(),
              originHeight));
      if (tick % gamePiecePublishStride == 0) {
        gamePiecesCenterPub.set(toPose3dArray(world.activeGamePiecePosesCenterOrigin()));
      }
    }
    int flexStride = (centerOriginOnly || blueOriginOnly) ? 4 : 1;
    if (tick % flexStride == 0) {
      Pose3d[] bluePanels = toPose3dArray(world.flexingFieldPanelPosesBlueOrigin());
      if (!blueOriginOnly) {
        double dx =
            snapshot.robotPoseCenterOrigin().xMeters() - snapshot.robotPoseBlueOrigin().xMeters();
        double dy =
            snapshot.robotPoseCenterOrigin().yMeters() - snapshot.robotPoseBlueOrigin().yMeters();
        Pose3d[] centerPanels = new Pose3d[bluePanels.length];
        for (int i = 0; i < bluePanels.length; i++) {
          var tr = bluePanels[i].getTranslation();
          centerPanels[i] =
              new Pose3d(
                  new Translation3d(tr.getX() + dx, tr.getY() + dy, tr.getZ()),
                  bluePanels[i].getRotation());
        }
        flexPanelsCenterPub.set(centerPanels);
      }
      if (!centerOriginOnly) {
        flexPanelsBluePub.set(bluePanels);
      }
    }
    if (!centerOriginOnly) {
      var allBlue = world.allRobotPosesBlueOrigin();
      if (!blueOriginOnly) {
        robotPosesBluePub.set(toFloorAlignedRobotPose3dArray(allBlue, originHeight));
      }
      npcRobotPosesBluePub.set(
          toFloorAlignedRobotPose3dArray(
              allBlue.size() > 1 ? allBlue.subList(1, allBlue.size()) : List.of(), originHeight));
      if (tick % gamePiecePublishStride == 0) {
        gamePiecesBluePub.set(toPose3dArray(world.activeGamePiecePosesBlueOrigin()));
      }
    }
    maxPerimFlexMmPub.set(world.maxPerimeterFlexMeters() * 1000.0);
    maxFunnelFlexDegPub.set(world.maxFunnelFlexDegrees());
  }

  /**
   * Converts YAPS telemetry poses to WPILib {@link Pose3d} values without changing their height.
   *
   * @param poses YAPS telemetry poses
   * @return one {@link Pose3d} per input pose, in the same order
   */
  public static Pose3d[] toPose3dArray(final List<AdvantageScopePoseBridge.TelemetryPose> poses) {
    Pose3d[] out = new Pose3d[poses.size()];
    for (int i = 0; i < poses.size(); i++) {
      out[i] = toPose3d(poses.get(i));
    }
    return out;
  }

  /**
   * Converts all in-flight projectiles in {@code snapshot} to Center-origin {@link Pose3d} values.
   *
   * @param snapshot simulation snapshot
   * @return array of projectile 3D poses
   */
  public static Pose3d[] toCenterOriginProjectilePoses3d(final YapsWorldSnapshot snapshot) {
    double dx =
        snapshot.robotPoseCenterOrigin().xMeters() - snapshot.robotPoseBlueOrigin().xMeters();
    double dy =
        snapshot.robotPoseCenterOrigin().yMeters() - snapshot.robotPoseBlueOrigin().yMeters();
    Pose3d[] blue = toProjectilePoses3d(snapshot);
    Pose3d[] out = new Pose3d[blue.length];
    for (int i = 0; i < blue.length; i++) {
      var tr = blue[i].getTranslation();
      out[i] =
          new Pose3d(
              new Translation3d(tr.getX() + dx, tr.getY() + dy, tr.getZ()), blue[i].getRotation());
    }
    return out;
  }

  @Override
  public void close() {
    robotPoseCenterPub.close();
    robotPoseBluePub.close();
    robotComponentPosesPub.close();
    projectilesPub.close();
    projectilesBluePub.close();
    robotPosesCenterPub.close();
    robotPosesBluePub.close();
    npcRobotPosesCenterPub.close();
    npcRobotPosesBluePub.close();
    gamePiecesCenterPub.close();
    gamePiecesBluePub.close();
    flexPanelsCenterPub.close();
    flexPanelsBluePub.close();
    maxPerimFlexMmPub.close();
    maxFunnelFlexDegPub.close();
    batteryVoltsPub.close();
    supplyCurrentPub.close();
    peakMotorTempPub.close();
    activeContactsPub.close();
    mujocoNativePub.close();
  }

  static Pose3d toFloorAlignedRobotPose3d(
      final AdvantageScopePoseBridge.TelemetryPose pose, final double originHeightMeters) {
    Pose3d raw = toPose3d(pose);
    return new Pose3d(raw.getX(), raw.getY(), raw.getZ() - originHeightMeters, raw.getRotation());
  }

  private static Pose3d[] toFloorAlignedRobotPose3dArray(
      final List<AdvantageScopePoseBridge.TelemetryPose> poses, final double originHeightMeters) {
    Pose3d[] out = new Pose3d[poses.size()];
    for (int i = 0; i < poses.size(); i++) {
      out[i] = toFloorAlignedRobotPose3d(poses.get(i), originHeightMeters);
    }
    return out;
  }
}
