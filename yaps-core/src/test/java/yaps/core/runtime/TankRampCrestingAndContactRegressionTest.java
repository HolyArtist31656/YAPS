// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Volts;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.config.TankRobotSimConfig;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.scene.FieldMaterialPreset;

/**
 * Drives the six wheels of a {@link TankRobotSimConfig} up an angled ramp and over its apex, and
 * checks every robot period of the way.
 */
@SuppressWarnings("deprecation") // The engine still uses RobotSimulationConfig.
final class TankRampCrestingAndContactRegressionTest {

  private static final double MASS = 42.0;
  private static final double WEIGHT = MASS * 9.80665;

  private static final double RAMP_X = 6.0;
  private static final double RAMP_Y = 4.0;
  private static final double RAMP_LENGTH = 1.12;
  private static final double RAMP_WIDTH = 1.85;

  /** Slopes of about 10 and 16 degrees. The higher one is that of the 2026 Bump. */
  private static final double[] CREST_HEIGHTS = {0.10, 0.165};

  private static final double VOLTS = 2.5;
  private static final int PERIODS = 300;

  // Bottom of the bumper box of the built-in robot, in its body frame. See ArenaMjcf.
  private static final double BUMPER_HALF_WIDTH = 0.42;
  private static final double BUMPER_BOTTOM_Z = -0.07;

  /** How deep soft contacts may give way. A wheel that tunnels goes much deeper. */
  private static final double WHEEL_SINK_LIMIT = 0.02;

  private static final double BUMPER_SINK_LIMIT = 0.01;

  private static TankRobotSimConfig robot() {
    return new TankRobotSimConfig().withMass(Kilograms.of(MASS));
  }

  private static ArenaFieldConfig.FieldRamp ramp(final double crestHeight) {
    return new ArenaFieldConfig.FieldRamp(
        "ramp", RAMP_X, RAMP_Y, RAMP_LENGTH, RAMP_WIDTH, crestHeight, FieldMaterialPreset.HDPE);
  }

  /** Returns the pose of every robot period while the robot drives over the ramp. */
  private static List<Pose3d> crossRamp(final double crestHeight, final double yaw) {
    var field =
        new ArenaFieldConfig(16.54, 8.07, null, List.of(ramp(crestHeight)), List.of(), List.of());
    var config =
        new SimWorldConfig(robot())
            .withField(field)
            .withFieldOrigin(FieldOrigin.BLUE)
            .withNativeRequired(true);
    List<Pose3d> poses = new ArrayList<>();
    try (SimWorld world = new SimWorld(config)) {
      double startX = RAMP_X - 1.5 * Math.cos(yaw);
      world.setSimPose(new Pose2d(startX, RAMP_Y, new Rotation2d(yaw)));
      world.getRobot(0).setTankVoltages(Volts.of(VOLTS), Volts.of(VOLTS));
      for (int i = 0; i < PERIODS; i++) {
        world.simIterate();
        poses.add(world.getSimPose3d());
        // Stop well past the ramp, long before a field wall.
        if ((world.getSimPose3d().getX() - RAMP_X) * Math.cos(yaw) > 1.2) {
          break;
        }
      }
    }
    return poses;
  }

  private static double terrainHeight(final double crestHeight, final double x, final double y) {
    if (Math.abs(y - RAMP_Y) >= 0.5 * RAMP_WIDTH) {
      return 0.0;
    }
    return Math.max(0.0, crestHeight * (1.0 - Math.abs(x - RAMP_X) / (0.5 * RAMP_LENGTH)));
  }

  /** Returns a point of the robot body frame in the field frame. */
  private static Translation3d inField(final Pose3d pose, final Translation3d inBody) {
    // The pose is lowered by the height of the body origin, so that it is 0 on the carpet.
    return pose.getTranslation()
        .plus(new Translation3d(0.0, 0.0, ArenaMjcf.RESTING_HEIGHT_METERS))
        .plus(inBody.rotateBy(pose.getRotation()));
  }

  /** Returns how far a wheel is above the carpet or the ramp. Negative means pressed into it. */
  private static double wheelGap(
      final double crestHeight, final Pose3d pose, final int axle, final int side) {
    TankRobotSimConfig robot = robot();
    double radius = robot.toImmutableConfig().wheelRadiusMeters();
    double drop = axle == 0 ? robot.toDriveLayout().centerDropMeters() : 0.0;
    Translation3d hub =
        inField(
            pose,
            new Translation3d(
                axle * robot.toDriveLayout().axleSpacingMeters(),
                side * 0.5 * robot.toImmutableConfig().trackWidthMeters(),
                radius - drop - ArenaMjcf.RESTING_HEIGHT_METERS));
    return Math.min(
        hub.getZ() - radius,
        RampContact.rampClearance(
            List.of(ramp(crestHeight)), radius, hub.getX(), hub.getY(), hub.getZ()));
  }

  private static Pose3d atApex(final List<Pose3d> poses) {
    Pose3d nearest = poses.getFirst();
    for (Pose3d pose : poses) {
      if (Math.abs(pose.getX() - RAMP_X) < Math.abs(nearest.getX() - RAMP_X)) {
        nearest = pose;
      }
    }
    return nearest;
  }

  /** Returns the share of the weight on the middle pair, as the drive model sees the pose. */
  private static double middleShare(final double crestHeight, final Pose3d pose) {
    TankRobotSimConfig robot = robot();
    var config = robot.toImmutableConfig();
    TankDriveModel drive =
        new TankDriveModel(
            config,
            robot.toDriveLayout(),
            DriveChassis.builtIn(config, true),
            List.of(ramp(crestHeight)),
            22.0);
    ChassisState state = new ChassisState();
    state.x = pose.getX();
    state.y = pose.getY();
    state.z = pose.getZ() + ArenaMjcf.RESTING_HEIGHT_METERS;
    var rotation = pose.getRotation().getQuaternion();
    state.qw = rotation.getW();
    state.qx = rotation.getX();
    state.qy = rotation.getY();
    state.qz = rotation.getZ();
    assertTrue(drive.measureGaps(state), "a wheel is on the ramp");
    drive.computeRampLoads(0.0, 0.0);
    return (drive.loadNewtons(TankDriveModel.LEFT, 1) + drive.loadNewtons(TankDriveModel.RIGHT, 1))
        / WEIGHT;
  }

  @Test
  void theRobotClimbsAndCrestsInBothDirections() {
    NativeLibraryTestSupport.requireMujoco();
    for (double height : CREST_HEIGHTS) {
      for (double yaw : new double[] {0.0, Math.PI}) {
        List<Pose3d> poses = crossRamp(height, yaw);
        String run = "height " + height + ", yaw " + yaw;
        double travelled = (poses.getLast().getX() - RAMP_X) * Math.cos(yaw);
        assertTrue(travelled > 1.0, run + ", ended at " + travelled);
        double highest = poses.stream().mapToDouble(Pose3d::getZ).max().orElseThrow();
        assertEquals(height, highest, 0.02, run);
        assertEquals(0.0, poses.getLast().getZ(), 0.01, run);
      }
    }
  }

  @Test
  void theLowerMiddlePairTakesTheRobotAtTheApex() {
    NativeLibraryTestSupport.requireMujoco();
    for (double height : CREST_HEIGHTS) {
      for (double yaw : new double[] {0.0, Math.PI}) {
        Pose3d apex = atApex(crossRamp(height, yaw));
        String run = "height " + height + ", yaw " + yaw;
        assertEquals(RAMP_X, apex.getX(), 0.03, run);
        double highestOuterGap = 0.0;
        for (int side = -1; side <= 1; side += 2) {
          double middle = wheelGap(height, apex, 0, side);
          assertTrue(middle < 0.01, run + ", middle wheel in the air by " + middle);
          highestOuterGap = Math.max(highestOuterGap, wheelGap(height, apex, 1, side));
          highestOuterGap = Math.max(highestOuterGap, wheelGap(height, apex, -1, side));
        }
        assertTrue(highestOuterGap > 0.02, run + ", outer gap " + highestOuterGap);
        double share = middleShare(height, apex);
        assertTrue(share > 0.85, run + ", middle pair carries " + share);
      }
    }
  }

  @Test
  void thePitchStaysContinuousOverTheApex() {
    NativeLibraryTestSupport.requireMujoco();
    for (double height : CREST_HEIGHTS) {
      double slope = Math.toDegrees(Math.atan2(height, 0.5 * RAMP_LENGTH));
      for (double yaw : new double[] {0.0, Math.PI}) {
        List<Pose3d> poses = crossRamp(height, yaw);
        double noseUp = 0.0;
        double noseDown = 0.0;
        double previous = 0.0;
        for (int i = 0; i < poses.size(); i++) {
          double pitch = Math.toDegrees(poses.get(i).getRotation().getY());
          String at = "height " + height + ", yaw " + yaw + ", period " + i + ", pitch " + pitch;
          // A jump of the whole swing from one face to the other would be twice the slope.
          assertTrue(Math.abs(pitch - previous) < 8.0, at + " after " + previous);
          assertTrue(Math.abs(pitch) < slope + 8.0, at);
          if (i > 0) {
            assertTrue(Math.abs(poses.get(i).getZ() - poses.get(i - 1).getZ()) < 0.03, at);
          }
          noseUp = Math.min(noseUp, pitch);
          noseDown = Math.max(noseDown, pitch);
          previous = pitch;
        }
        // Positive pitch is nose down.
        assertTrue(noseUp < -0.7 * slope, "nose up " + noseUp + " on a slope of " + slope);
        assertTrue(noseDown > 0.7 * slope, "nose down " + noseDown + " on a slope of " + slope);
      }
    }
  }

  @Test
  void neitherWheelsNorChassisTunnelIntoTheRamp() {
    NativeLibraryTestSupport.requireMujoco();
    for (double height : CREST_HEIGHTS) {
      for (double yaw : new double[] {0.0, Math.PI}) {
        List<Pose3d> poses = crossRamp(height, yaw);
        assertFalse(poses.isEmpty());
        for (int i = 0; i < poses.size(); i++) {
          Pose3d pose = poses.get(i);
          String at = "height " + height + ", yaw " + yaw + ", period " + i;
          for (int axle = -1; axle <= 1; axle++) {
            for (int side = -1; side <= 1; side += 2) {
              double gap = wheelGap(height, pose, axle, side);
              assertTrue(gap > -WHEEL_SINK_LIMIT, at + ", wheel gap " + gap);
            }
          }
          // The underside of the bumper box, point by point, so that the apex cannot poke in.
          for (int ix = -10; ix <= 10; ix++) {
            for (int iy = -2; iy <= 2; iy++) {
              Translation3d point =
                  inField(
                      pose,
                      new Translation3d(
                          0.1 * ix * BUMPER_HALF_WIDTH,
                          0.5 * iy * BUMPER_HALF_WIDTH,
                          BUMPER_BOTTOM_Z));
              double clearance = point.getZ() - terrainHeight(height, point.getX(), point.getY());
              assertTrue(clearance > -BUMPER_SINK_LIMIT, at + ", bumper clearance " + clearance);
            }
          }
        }
      }
    }
  }
}
