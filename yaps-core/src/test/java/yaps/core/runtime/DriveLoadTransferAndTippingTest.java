// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/** Verifies that drive force acts at the carpet, within the grip of each wheel. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class DriveLoadTransferAndTippingTest {

  private static final double MASS = 56.0;
  private static final double GRAVITY = 9.80665;

  /** Bottom of a wheel in the body frame, with the front and rear wheels at +-0.32 m. */
  private static final double WHEEL_X = 0.32;

  private static final double WHEEL_Z = -0.15;

  /** Setpoint rate that reaches full speed at once. */
  private static final double HARD_LAUNCH = 1000.0;

  private static RobotSimulationConfig robot(
      final SwerveWheelPreset wheel, final double centerOfMassHeight) {
    return RobotSimulationConfig.builder()
        .withYassSwerve(wheel, MASS, 0.60)
        .withDriveCurrentLimits(120.0, 70.0)
        .withCenterOfMassHeightMeters(centerOfMassHeight)
        .build();
  }

  /** Height of the lowest point of an axle above the carpet. */
  private static double axleHeight(final TelemetryPose pose, final double bodyX) {
    double r20 = 2.0 * (pose.qx() * pose.qz() - pose.qw() * pose.qy());
    double r22 = upZ(pose);
    return pose.zMeters() + r20 * bodyX + r22 * WHEEL_Z;
  }

  private static double upZ(final TelemetryPose pose) {
    return 1.0 - 2.0 * (pose.qx() * pose.qx() + pose.qy() * pose.qy());
  }

  /** Highest front and rear axle, and lowest up axis, during one maneuver. */
  private record Lift(double front, double rear, double minUp) {}

  /**
   * Drives forward and records how far the axles lift.
   *
   * @param setpointAcceleration rate of the speed setpoint in m/s^2, up to 3.5 m/s
   * @param brakes true to record only a sudden stop after the run-up, false for the run-up
   */
  private static Lift drive(
      final RobotSimulationConfig config, final double setpointAcceleration, final boolean brakes) {
    try (YapsWorld world =
        YapsWorld.createArena(
            config,
            NativeLibraryTestSupport.requireMujoco(),
            1,
            1,
            ArenaTestScenes.RADIUS,
            ArenaTestScenes.MASS,
            List.of(),
            ArenaTestScenes.rebuiltField())) {
      double front = 0.0;
      double rear = 0.0;
      double minUp = 1.0;
      int runUpTicks = 60;
      world.setRobotPose(6.0, 1.2, 0.15, 0.0, true);
      for (int tick = 0; tick < (brakes ? 2 * runUpTicks : runUpTicks); tick++) {
        boolean stopping = tick >= runUpTicks;
        double speed = stopping ? 0.0 : Math.min(3.5, setpointAcceleration * 0.02 * (tick + 1));
        world.setHolonomicDriveTarget(speed, 0.0, 0.0);
        TelemetryPose pose = world.stepRobotPeriod().robotPoseBlueOrigin();
        if (stopping == brakes) {
          front = Math.max(front, axleHeight(pose, WHEEL_X));
          rear = Math.max(rear, axleHeight(pose, -WHEEL_X));
          minUp = Math.min(minUp, upZ(pose));
        }
      }
      return new Lift(front, rear, minUp);
    }
  }

  @Test
  void lowRobotStaysFlatWhenLaunchingAndBraking() {
    RobotSimulationConfig config =
        robot(
            SwerveWheelPreset.BILLET_BLUE_NITRILE,
            RobotSimulationConfig.DEFAULT_CENTER_OF_MASS_HEIGHT_METERS);
    for (boolean brakes : new boolean[] {false, true}) {
      Lift lift = drive(config, HARD_LAUNCH, brakes);
      assertTrue(lift.front() < 0.005 && lift.rear() < 0.005, "brakes=" + brakes + " " + lift);
      assertTrue(lift.minUp() > 0.999, "brakes=" + brakes + " " + lift);
    }
  }

  @Test
  void topHeavyRobotLiftsItsFrontWheelsOnAHardLaunch() {
    Lift lift = drive(robot(SwerveWheelPreset.VEX_GRIP_V2, 0.45), HARD_LAUNCH, false);
    assertTrue(lift.front() > 0.10 && lift.rear() < 0.02, lift.toString());
    assertTrue(lift.minUp() < 0.95, lift.toString());
  }

  @Test
  void topHeavyRobotLiftsItsRearWheelsOnASuddenStop() {
    // A 3 m/s^2 run-up is below the 0.30 / 0.45 * g = 6.5 m/s^2 that lifts the front wheels.
    RobotSimulationConfig config = robot(SwerveWheelPreset.VEX_GRIP_V2, 0.45);
    Lift runUp = drive(config, 3.0, false);
    assertTrue(runUp.front() < 0.01, runUp.toString());
    Lift stop = drive(config, 3.0, true);
    assertTrue(stop.rear() > 0.10, stop.toString());
  }

  @Test
  void evenTallerRobotFallsOverBackward() {
    Lift lift = drive(robot(SwerveWheelPreset.VEX_GRIP_V2, 0.50), HARD_LAUNCH, false);
    assertTrue(lift.minUp() < 0.0, lift.toString());
  }

  @Test
  void topHeavyRobotStaysFlatWhenItsTreadSlipsFirst() {
    // friction * height = 0.65 * 0.42 = 0.27 m, below the 0.30 m half stance.
    RobotSimulationConfig config = robot(SwerveWheelPreset.COLSON_PERFORMA_WORN, 0.42);
    for (boolean brakes : new boolean[] {false, true}) {
      Lift lift = drive(config, HARD_LAUNCH, brakes);
      assertTrue(lift.front() < 0.01 && lift.rear() < 0.01, "brakes=" + brakes + " " + lift);
    }
  }

  @Test
  void driveForceActsAtTheCarpetBelowTheCenterOfMass() {
    for (double height : new double[] {0.154, 0.40}) {
      SwerveDriveModel drive =
          new SwerveDriveModel(
              robot(SwerveWheelPreset.BILLET_BLUE_NITRILE, height), List.of(), false, 22.0);
      drive.setVelocityTarget(4.0, 3.0, 0.0);
      drive.step(restingRobot(), 12.0, 1.0, false, 0.001);
      assertTrue(drive.forceX() > 100.0 && drive.forceY() > 100.0);
      assertEquals(-height * drive.forceX(), drive.torqueY(), 1.0e-9);
      assertEquals(height * drive.forceY(), drive.torqueX(), 1.0e-9);
    }
  }

  @Test
  void combinedTranslationAndYawStayWithinTheGripOfFourWheels() {
    SwerveWheelPreset wheel = SwerveWheelPreset.BILLET_BLUE_NITRILE;
    double totalGrip = wheel.staticFrictionLongitudinal() * MASS * GRAVITY;
    double corner = Math.hypot(0.30, 0.30);
    double largest = 0.0;
    for (int k = 0; k < 16; k++) {
      double angle = Math.PI * k / 8.0;
      for (double spin : new double[] {-20.0, -8.0, -3.0, 0.0, 3.0, 8.0, 20.0}) {
        SwerveDriveModel drive = new SwerveDriveModel(robot(wheel, 0.154), List.of(), false, 22.0);
        drive.setVelocityTarget(6.0 * Math.cos(angle), 6.0 * Math.sin(angle), spin);
        drive.step(restingRobot(), 12.0, 1.0, false, 0.001);
        double force = Math.hypot(drive.forceX(), drive.forceY());
        double yawForce = Math.abs(drive.torqueZ()) / corner;
        assertTrue(force <= totalGrip * (1.0 + 1.0e-12), "force=" + force);
        assertTrue(yawForce <= totalGrip * (1.0 + 1.0e-12), "yawForce=" + yawForce);
        // Four equally loaded wheels at the corners of a square reach at most the mean of
        // |u + t| over the wheel directions t, about 1.31 times the total grip. Capping force and
        // torque separately would allow 1.71 times.
        double alignment = Math.atan2(drive.forceY(), drive.forceX());
        double bound = 0.0;
        for (int w = 0; w < 4; w++) {
          double tangent = Math.PI * (0.25 + 0.5 * w);
          bound +=
              0.25 * Math.hypot(1.0 + Math.cos(tangent - alignment), Math.sin(tangent - alignment));
        }
        assertTrue(force + yawForce <= bound * totalGrip * (1.0 + 1.0e-9), "k=" + k + " " + spin);
        largest = Math.max(largest, (force + yawForce) / totalGrip);
      }
    }
    assertTrue(largest > 1.1, "The robot should use most of the combined grip: " + largest);
  }

  @Test
  void liftedWheelsLoseTheirGrip() {
    ChassisState airborne = restingRobot();
    airborne.z += 0.05;
    SwerveDriveModel drive =
        new SwerveDriveModel(
            robot(SwerveWheelPreset.BILLET_BLUE_NITRILE, 0.154),
            ArenaTestScenes.rebuiltField().toFieldConfig(16.54, 8.07).ramps(),
            false,
            22.0);
    drive.setVelocityTarget(4.0, 0.0, 1.0);
    drive.step(airborne, 12.0, 1.0, false, 0.001);
    assertEquals(0.0, drive.forceX());
    assertEquals(0.0, drive.torqueZ());

    // On top of a Bump the wheels rest on the slopes, so a robot this high does have grip.
    airborne.x = 4.62;
    airborne.y = 2.38;
    airborne.z = 0.15 + 0.165 * (1.0 - 0.30 / 0.56);
    drive.step(airborne, 12.0, 1.0, false, 0.001);
    assertTrue(drive.forceX() > 100.0, "forceX=" + drive.forceX());
  }

  /** Asks for far more force than the tires have, so the force is the grip. */
  @Test
  void theMaterialOfARampSetsTheGripOfTheWheelsOnIt() {
    ChassisState onRamp = restingRobot();
    onRamp.x = 4.62;
    onRamp.y = 2.38;
    onRamp.z = 0.15 + 0.165 * (1.0 - 0.30 / 0.56);
    double carpet = gripForce(FieldMaterialPreset.HDPE, restingRobot());
    double plywood = gripForce(FieldMaterialPreset.PLYWOOD_BUMP, onRamp);
    double plastic = gripForce(FieldMaterialPreset.HDPE, onRamp);
    assertEquals(carpet, plywood, 1.0e-9);
    assertEquals(0.42 * carpet, plastic, 1.0e-9);

    // Only the front wheels are on the ramp. They and the rear wheels carry the same load at rest.
    onRamp.x = 4.62 - 0.56 - 0.20;
    onRamp.z = 0.15;
    assertEquals(0.71 * carpet, gripForce(FieldMaterialPreset.HDPE, onRamp), 1.0e-9);
  }

  private static double gripForce(final FieldMaterialPreset material, final ChassisState state) {
    var ramp = new ArenaFieldConfig.FieldRamp("ramp", 4.62, 2.38, 1.12, 1.85, 0.165, material);
    SwerveDriveModel drive =
        new SwerveDriveModel(
            robot(SwerveWheelPreset.BILLET_BLUE_NITRILE, 0.154), List.of(ramp), false, 22.0);
    drive.setVelocityTarget(50.0, 0.0, 0.0);
    drive.step(state, 12.0, 1.0, false, 0.001);
    return drive.forceX();
  }

  /** The slope needs a friction coefficient of 0.6. The tread has 1.15 on carpet. */
  @Test
  void aSteepRampOfPlasticIsTooSlipperyToCross() {
    double farFoot = 9.0;
    double crest = 8.0;
    assertTrue(driveOverSteepRamp(FieldMaterialPreset.PLYWOOD_BUMP) > farFoot);
    assertTrue(driveOverSteepRamp(FieldMaterialPreset.HDPE) < crest);
  }

  /** Returns the X that a robot reaches in 4 s at 1.5 m/s, from 1 m before the ramp. */
  private static double driveOverSteepRamp(final FieldMaterialPreset material) {
    ArenaFieldConfig field =
        new ArenaFieldConfig(
            16.54,
            8.21,
            null,
            List.of(new ArenaFieldConfig.FieldRamp("ramp", 8.0, 4.0, 2.0, 2.0, 0.6, material)),
            List.of(),
            List.of());
    SimWorldConfig config =
        new SimWorldConfig(new RobotSimConfig())
            .withFieldOrigin(FieldOrigin.BLUE)
            .withField(field)
            .withNativeRequired(true);
    try (SimWorld world = new SimWorld(config, NativeLibraryTestSupport.requireMujoco())) {
      world.setSimPose(new Pose2d(6.0, 4.0, new Rotation2d()));
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.5, 0.0, 0.0));
      for (int i = 0; i < 200; i++) {
        world.simIterate();
      }
      return world.getSimPose().getX();
    }
  }

  @Test
  void centerOfMassHeightMustBePositive() {
    for (double height : new double[] {0.0, -0.1, Double.NaN, Double.POSITIVE_INFINITY}) {
      var builder = RobotSimulationConfig.builder().withCenterOfMassHeightMeters(height);
      assertThrows(IllegalArgumentException.class, builder::build);
    }
    assertEquals(0.154, RobotSimulationConfig.builder().build().centerOfMassHeightMeters());
  }

  private static ChassisState restingRobot() {
    ChassisState state = new ChassisState();
    state.setLevelPose(8.0, 1.2, ArenaMjcf.RESTING_HEIGHT_METERS, 0.0);
    return state;
  }
}
