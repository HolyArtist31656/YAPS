// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import org.jspecify.annotations.Nullable;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.Publisher;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import yaps.core.field.FieldOrigin;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.telemetry.SimWorldTelemetrySink;
import yaps.core.telemetry.TelemetryVerbosity;

/**
 * Publishes a {@link SimWorld} to NetworkTables, for AdvantageScope.
 *
 * <p>{@code SimWorldConfig.withTelemetry(...)} creates one for you. Create it yourself and pass it
 * to {@code withTelemetrySink(...)} only if you need the options of {@link
 * SimWorldTelemetryConfig}.
 *
 * <p>Only the topics of the chosen {@link TelemetryVerbosity} exist. With {@link FieldOrigin#BLUE},
 * the names of all pose topics end in {@code BlueOrigin}, except {@code RobotComponentPoses}, whose
 * poses are relative to the robot.
 *
 * <ul>
 *   <li>{@code LOW}: {@code RobotPose}, {@code BatteryVoltageVolts}
 *   <li>{@code MID} adds {@code RobotPoses}, {@code NpcRobotPoses}, {@code RobotComponentPoses},
 *       {@code GamePieces}, {@code Projectiles}, {@code SupplyCurrentAmps}, {@code BrownedOut}
 *   <li>{@code HIGH} adds {@code FlexingFieldPanels}, {@code MaxPerimeterFlexMm}, {@code
 *       MaxFunnelFlexDeg}, {@code ActiveContacts}, {@code MujocoNativeActive}, {@code
 *       PeakMotorTempCelsius}, {@code ImuAccel(X|Y|Z)MpsSq}, {@code ImuGyro(X|Y|Z)RadPerSec}
 * </ul>
 */
public final class SimWorldTelemetry implements SimWorldTelemetrySink {

  /** Simulated times are multiples of 1 ms, so this absorbs rounding only. */
  private static final double TIME_TOLERANCE_SECONDS = 1.0e-6;

  private final FieldOrigin origin;
  private final String poseSuffix;
  private final NetworkTable table;
  private final List<Publisher> publishers = new ArrayList<>();
  private final StructPublisher<Pose3d> robotPose;
  private final DoublePublisher batteryVoltage;
  private final @Nullable MidTopics midTopics;
  private final @Nullable HighTopics highTopics;

  /**
   * Creates the publishers for one world.
   *
   * @param config table, level and origin
   */
  public SimWorldTelemetry(final SimWorldTelemetryConfig config) {
    Objects.requireNonNull(config, "config must not be null");
    origin = config.getFieldOrigin();
    poseSuffix = origin == FieldOrigin.BLUE ? "BlueOrigin" : "";
    table =
        config
            .getNetworkTableInstance()
            .orElseGet(NetworkTableInstance::getDefault)
            .getTable(config.getTableName());
    TelemetryVerbosity verbosity = config.getTelemetryVerbosity();
    robotPose = opened(table.getStructTopic("RobotPose" + poseSuffix, Pose3d.struct).publish());
    batteryVoltage = number("BatteryVoltageVolts");
    midTopics =
        verbosity.compareTo(TelemetryVerbosity.MID) >= 0
            ? new MidTopics(config.getGamePiecePeriod().in(Seconds))
            : null;
    highTopics = verbosity.compareTo(TelemetryVerbosity.HIGH) >= 0 ? new HighTopics() : null;
  }

  /** Topics that {@link TelemetryVerbosity#MID} adds. */
  private final class MidTopics {
    private final StructArrayPublisher<Pose3d> robotPoses = poses("RobotPoses");
    private final StructArrayPublisher<Pose3d> otherRobotPoses = poses("NpcRobotPoses");
    // Relative to the robot, so the name has no origin suffix.
    private final StructArrayPublisher<Pose3d> componentPoses =
        opened(table.getStructArrayTopic("RobotComponentPoses", Pose3d.struct).publish());
    private final StructArrayPublisher<Pose3d> gamePieces = poses("GamePieces");
    private final StructArrayPublisher<Pose3d> projectiles = poses("Projectiles");
    private final DoublePublisher supplyCurrent = number("SupplyCurrentAmps");
    private final BooleanPublisher brownedOut = flag("BrownedOut");
    private final double gamePiecePeriodSeconds;
    private double nextGamePieceSeconds = Double.NEGATIVE_INFINITY;

    private MidTopics(final double gamePiecePeriodSeconds) {
      this.gamePiecePeriodSeconds = gamePiecePeriodSeconds;
    }

    private void publish(final SimWorld world, final YapsWorldSnapshot snapshot) {
      List<Pose3d> robots = world.getRobotPoses(origin);
      robotPoses.set(toArray(robots));
      otherRobotPoses.set(toArray(robots.subList(1, robots.size())));
      componentPoses.set(toArray(world.getRobot(0).getComponentPoses()));
      projectiles.set(toArray(world.getProjectilePoses(origin)));
      supplyCurrent.set(snapshot.totalSupplyCurrentAmps());
      brownedOut.set(world.isBrownedOut());
      double now = snapshot.simulatedTimeSeconds();
      if (now >= nextGamePieceSeconds) {
        nextGamePieceSeconds = now + gamePiecePeriodSeconds - TIME_TOLERANCE_SECONDS;
        gamePieces.set(toArray(world.getGamePieces().getPoses(origin)));
      }
    }
  }

  /** Topics that {@link TelemetryVerbosity#HIGH} adds. */
  private final class HighTopics {
    private final StructArrayPublisher<Pose3d> fieldPanels = poses("FlexingFieldPanels");
    private final DoublePublisher perimeterFlex = number("MaxPerimeterFlexMm");
    private final DoublePublisher funnelFlex = number("MaxFunnelFlexDeg");
    private final IntegerPublisher contacts =
        opened(table.getIntegerTopic("ActiveContacts").publish());
    private final BooleanPublisher nativeActive = flag("MujocoNativeActive");
    private final DoublePublisher motorTemperature = number("PeakMotorTempCelsius");
    private final DoublePublisher accelX = number("ImuAccelXMpsSq");
    private final DoublePublisher accelY = number("ImuAccelYMpsSq");
    private final DoublePublisher accelZ = number("ImuAccelZMpsSq");
    private final DoublePublisher gyroX = number("ImuGyroXRadPerSec");
    private final DoublePublisher gyroY = number("ImuGyroYRadPerSec");
    private final DoublePublisher gyroZ = number("ImuGyroZRadPerSec");

    private void publish(final SimWorld world, final YapsWorldSnapshot snapshot) {
      fieldPanels.set(toArray(world.getFieldPanelPoses(origin)));
      perimeterFlex.set(world.getMaxPerimeterFlex().in(Millimeters));
      funnelFlex.set(world.getMaxFunnelFlex().in(Degrees));
      contacts.set(snapshot.activeContactCount());
      nativeActive.set(snapshot.mujocoNativeActive());
      motorTemperature.set(snapshot.peakMotorWindingTempCelsius());
      accelX.set(snapshot.imuSample().accelXMpsSq());
      accelY.set(snapshot.imuSample().accelYMpsSq());
      accelZ.set(snapshot.imuSample().accelZMpsSq());
      gyroX.set(snapshot.imuSample().gyroXRadPerSec());
      gyroY.set(snapshot.imuSample().gyroYRadPerSec());
      gyroZ.set(snapshot.imuSample().gyroZRadPerSec());
    }
  }

  @Override
  public void publish(final SimWorld world) {
    YapsWorldSnapshot snapshot = world.getSnapshot();
    robotPose.set(world.getRobotPoses(origin).getFirst());
    batteryVoltage.set(snapshot.batteryVoltageVolts());
    if (midTopics != null) {
      midTopics.publish(world, snapshot);
    }
    if (highTopics != null) {
      highTopics.publish(world, snapshot);
    }
  }

  /** Removes the topics of this world from NetworkTables. */
  @Override
  public void close() {
    publishers.forEach(Publisher::close);
    publishers.clear();
  }

  private StructArrayPublisher<Pose3d> poses(final String name) {
    return opened(table.getStructArrayTopic(name + poseSuffix, Pose3d.struct).publish());
  }

  private DoublePublisher number(final String name) {
    return opened(table.getDoubleTopic(name).publish());
  }

  private BooleanPublisher flag(final String name) {
    return opened(table.getBooleanTopic(name).publish());
  }

  private <P extends Publisher> P opened(final P publisher) {
    publishers.add(publisher);
    return publisher;
  }

  private static Pose3d[] toArray(final List<Pose3d> poses) {
    return poses.toArray(Pose3d[]::new);
  }
}
