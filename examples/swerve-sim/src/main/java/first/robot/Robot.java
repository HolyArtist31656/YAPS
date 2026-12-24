// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package first.robot;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Distance;
import yaps.core.config.RobotSimConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;
import yaps.fieldpack.rebuilt.RebuiltField;
import yaps.wpilib.SwerveDriveSim;

/**
 * Drives laps around the blue Hub of the 2026 REBUILT field and shoots one FUEL per lap.
 *
 * <p>The methods have the names that {@code TimedRobot} uses, so you can move this class into your
 * robot project and add {@code extends TimedRobot}.
 */
public final class Robot implements AutoCloseable {

  /** How the robot code drives the simulated robot. */
  public enum DriveMode {
    /** Asks for a robot speed. YAPS runs the motors. The quickest way to start. */
    CHASSIS_SPEEDS,
    /** Sends four motor voltages and wheel angles, as your own swerve code does. */
    MOTOR_VOLTAGE
  }

  private static final Distance TRACK_WIDTH = Inches.of(22.75);
  private static final Distance WHEEL_RADIUS = Inches.of(2.0);
  private static final double GEARING = 6.75;

  /**
   * Over one Bump, behind the Hub, back over the other Bump, and home.
   *
   * <p>WPILib 2027 measures from the center of the field. X points to the blue wall.
   */
  private static final List<Translation2d> LAP =
      List.of(
          new Translation2d(5.87, -1.655),
          new Translation2d(1.77, -1.655),
          new Translation2d(1.77, 1.655),
          new Translation2d(5.87, 1.655),
          new Translation2d(6.27, 0.0));

  /** The robot always faces the red wall. */
  private static final Rotation2d HEADING = Rotation2d.k180deg;

  private static final double MAX_SPEED = 3.0;
  private static final double SPEED_PER_METER = 3.0;
  private static final double TURN_PER_RADIAN = 4.0;
  private static final double CLOSE_ENOUGH_METERS = 0.15;

  /** Leaves the shooter upwards and toward the Hub, in meters per second. */
  private static final Translation3d SHOT = new Translation3d(-2.8, 0.0, 6.0);

  private static final double SHOOTER_HEIGHT_METERS = 0.7;

  private final DriveMode mode;
  private final SwerveDriveKinematics kinematics;
  private final List<DriveModule> modules;
  private final SimWorld world;
  private final SwerveDriveSim swerveSim;

  private int nextPoint;
  private int shotCount;
  private int scoreCount;

  /** Creates the robot in {@link DriveMode#CHASSIS_SPEEDS}. */
  public Robot() {
    this(DriveMode.CHASSIS_SPEEDS);
  }

  /**
   * Creates the robot and its simulated field.
   *
   * @param mode how the robot code drives the simulated robot
   */
  public Robot(final DriveMode mode) {
    this(mode, false);
  }

  /** Creates the robot; {@code headless} leaves out MuJoCo, for quick tests. */
  Robot(final DriveMode mode, final boolean headless) {
    this.mode = mode;

    double half = TRACK_WIDTH.in(Meters) / 2.0;
    this.kinematics =
        new SwerveDriveKinematics(
            new Translation2d(half, half),
            new Translation2d(half, -half),
            new Translation2d(-half, half),
            new Translation2d(-half, -half));
    double rotorRadiansPerMeter = GEARING / WHEEL_RADIUS.in(Meters);
    this.modules =
        List.of(
            new DriveModule("front left drive", rotorRadiansPerMeter),
            new DriveModule("front right drive", rotorRadiansPerMeter),
            new DriveModule("back left drive", rotorRadiansPerMeter),
            new DriveModule("back right drive", rotorRadiansPerMeter));

    // 1. Describe your robot.
    RobotSimConfig robotConfig =
        new RobotSimConfig()
            .withMass(Kilograms.of(56.0))
            .withTrackWidth(TRACK_WIDTH)
            .withWheel(SwerveWheelPreset.BILLET_BLUE_NITRILE)
            .withWheelRadius(WHEEL_RADIUS)
            .withDriveMotor(DCMotor.getKrakenX60Foc(1))
            .withGearing(GEARING);

    // 2. Put it on a field.
    this.world =
        new SimWorld(
            new SimWorldConfig(robotConfig)
                .withSeasonField(RebuiltField.FIELD_ID)
                .withGamePieceCount(8)
                .withHeadless(headless)
                .withTelemetry("YAPS", TelemetryVerbosity.MID));

    // Only for MOTOR_VOLTAGE: connect the four drive motors.
    this.swerveSim =
        new SwerveDriveSim(
                world,
                modules.get(0).motor(),
                modules.get(1).motor(),
                modules.get(2).motor(),
                modules.get(3).motor())
            .withModuleAngles(
                modules.get(0)::angle,
                modules.get(1)::angle,
                modules.get(2)::angle,
                modules.get(3)::angle);
  }

  /** Drives toward the next point of the lap. */
  public void autonomousPeriodic() {
    // Your robot reads this from its pose estimator. The example takes it from the simulation.
    Pose2d pose = world.getSimPose();
    Translation2d toTarget = LAP.get(nextPoint).minus(pose.getTranslation());
    double distance = toTarget.getNorm();
    if (distance < CLOSE_ENOUGH_METERS) {
      nextPoint = (nextPoint + 1) % LAP.size();
      if (nextPoint == 0) {
        shoot(pose);
      }
    }

    double speed = Math.min(MAX_SPEED, SPEED_PER_METER * distance);
    double scale = distance > 1e-6 ? speed / distance : 0.0;
    drive(
        new ChassisVelocities(
            toTarget.getX() * scale,
            toTarget.getY() * scale,
            -TURN_PER_RADIAN * pose.getRotation().minus(HEADING).getRadians()));
  }

  private void drive(final ChassisVelocities fieldRelative) {
    if (mode == DriveMode.CHASSIS_SPEEDS) {
      world.setFieldRelativeChassisSpeeds(fieldRelative);
      return;
    }
    Rotation2d heading = world.getSimPose().getRotation();
    SwerveModuleVelocity[] targets =
        kinematics.toSwerveModuleVelocities(fieldRelative.toRobotRelative(heading));
    for (int i = 0; i < targets.length; i++) {
      modules.get(i).setTarget(targets[i]);
    }
  }

  private void shoot(final Pose2d pose) {
    Translation3d shooter = new Translation3d(pose.getX(), pose.getY(), SHOOTER_HEIGHT_METERS);
    if (world.getGamePieces().launch(shooter, SHOT) >= 0) {
      shotCount++;
    }
  }

  /** Advances the simulated world by one 20 ms loop and publishes it. */
  public void simulationPeriodic() {
    // 3. Step it from the robot loop.
    if (mode == DriveMode.CHASSIS_SPEEDS) {
      world.simIterate();
    } else {
      swerveSim.simIterate(); // This also calls world.simIterate().
    }
    world.updateTelemetry();
    scoreCount += world.getGamePieces().pollScored().size();
  }

  /** Returns the simulated world, for tests. */
  SimWorld world() {
    return world;
  }

  /** Returns how many FUEL the robot shot. */
  int shotCount() {
    return shotCount;
  }

  /** Returns how many FUEL went into a Hub. */
  int scoreCount() {
    return scoreCount;
  }

  @Override
  public void close() {
    world.close();
  }
}
