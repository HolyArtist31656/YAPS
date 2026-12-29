// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;
import yaps.core.field.FieldOrigin;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;
import yaps.spi.HardwareSimulationAdapter;

/**
 * One robot of a {@link SimWorld}. Get it with {@link SimWorld#getRobot}.
 *
 * <p>Robot 0 is yours. Only it has motors, so only it can be driven with module voltages. All
 * robots can be driven with chassis speeds.
 *
 * <p>The last drive call decides how robot 0 drives: {@link #setFieldRelativeChassisSpeeds} lets
 * YAPS steer the modules, and {@link #setModuleInputs} uses your voltages and angles.
 */
@SuppressWarnings("deprecation") // Wraps the engine.
public final class SimRobot {

  private final YapsWorld engine;
  private final FieldFrame frame;
  private final int index;

  SimRobot(final YapsWorld engine, final FieldFrame frame, final int index) {
    this.engine = engine;
    this.frame = frame;
    this.index = index;
  }

  /**
   * Returns the number of this robot.
   *
   * @return index from 0
   */
  public int getIndex() {
    return index;
  }

  /**
   * Returns where the robot really is, seen from above.
   *
   * @return pose from the origin of {@link SimWorldConfig#withFieldOrigin}
   */
  public Pose2d getSimPose() {
    return getSimPose3d().toPose2d();
  }

  /**
   * Returns where the robot really is, with tilt and height.
   *
   * @return pose from the origin of {@link SimWorldConfig#withFieldOrigin}; {@code z} is 0 when the
   *     wheels stand on the carpet
   */
  public Pose3d getSimPose3d() {
    return getSimPose3d(frame.origin());
  }

  Pose3d getSimPose3d(final FieldOrigin origin) {
    Pose3d pose = engine.fromBlueOrigin(engine.robotPoseBlueOrigin(index), origin).toPose3d();
    return new Pose3d(
        pose.getX(),
        pose.getY(),
        pose.getZ() - engine.robotOriginHeightMeters(),
        pose.getRotation());
  }

  /**
   * Drives the robot at a velocity, as far as its grip and its motors allow. It holds until the
   * next drive call.
   *
   * <p>In a headless world only robot 0 moves.
   *
   * @param fieldRelativeChassisSpeeds velocity along the axes of the field, which point as {@link
   *     SimWorldConfig#withFieldOrigin} says
   */
  public void setFieldRelativeChassisSpeeds(final ChassisVelocities fieldRelativeChassisSpeeds) {
    requireSwerve("setFieldRelativeChassisSpeeds(...)");
    engine.setRobotHolonomicDriveTarget(
        index,
        frame.toBlueDirection(fieldRelativeChassisSpeeds.vx),
        frame.toBlueDirection(fieldRelativeChassisSpeeds.vy),
        fieldRelativeChassisSpeeds.omega);
  }

  /**
   * Drives the robot with a motor voltage and an angle for each swerve module. They hold until the
   * next drive call.
   *
   * <p>Motors from {@code RobotSimConfig.withDriveAdapters(...)} replace these voltages once they
   * have sent one other than zero. Use {@link #setModuleAngles} with them.
   *
   * @param frontLeftVoltage front-left drive motor voltage
   * @param frontRightVoltage front-right drive motor voltage
   * @param backLeftVoltage back-left drive motor voltage
   * @param backRightVoltage back-right drive motor voltage
   * @param frontLeftAngle front-left module angle, zero forward and counter-clockwise positive
   * @param frontRightAngle front-right module angle
   * @param backLeftAngle back-left module angle
   * @param backRightAngle back-right module angle
   * @throws IllegalStateException if this is not robot 0
   */
  public void setModuleInputs(
      final Voltage frontLeftVoltage,
      final Voltage frontRightVoltage,
      final Voltage backLeftVoltage,
      final Voltage backRightVoltage,
      final Rotation2d frontLeftAngle,
      final Rotation2d frontRightAngle,
      final Rotation2d backLeftAngle,
      final Rotation2d backRightAngle) {
    requireMotors();
    requireSwerve("setModuleInputs(...)");
    engine.setDriveModuleInputs(
        frontLeftVoltage.in(Volts),
        frontRightVoltage.in(Volts),
        backLeftVoltage.in(Volts),
        backRightVoltage.in(Volts),
        frontLeftAngle.getRadians(),
        frontRightAngle.getRadians(),
        backLeftAngle.getRadians(),
        backRightAngle.getRadians());
  }

  /**
   * Points the swerve modules and leaves their voltages alone. Call it every robot period when the
   * voltages come from {@code RobotSimConfig.withDriveAdapters(...)}.
   *
   * @param frontLeftAngle front-left module angle, zero forward and counter-clockwise positive
   * @param frontRightAngle front-right module angle
   * @param backLeftAngle back-left module angle
   * @param backRightAngle back-right module angle
   * @throws IllegalStateException if this is not robot 0
   */
  public void setModuleAngles(
      final Rotation2d frontLeftAngle,
      final Rotation2d frontRightAngle,
      final Rotation2d backLeftAngle,
      final Rotation2d backRightAngle) {
    requireMotors();
    requireSwerve("setModuleAngles(...)");
    engine.setDriveModuleAngles(
        frontLeftAngle.getRadians(),
        frontRightAngle.getRadians(),
        backLeftAngle.getRadians(),
        backRightAngle.getRadians());
  }

  /**
   * Drives a robot from {@code TankRobotSimConfig} with a voltage for each side. They hold until
   * the next call.
   *
   * <p>Motors from {@code TankRobotSimConfig.withDriveAdapters(...)} replace these voltages once
   * they have sent one other than zero.
   *
   * @param leftVoltage voltage of the left motors, positive forward
   * @param rightVoltage voltage of the right motors, positive forward
   * @throws IllegalStateException if this is not robot 0 or it has no tank drive
   */
  public void setTankVoltages(final Voltage leftVoltage, final Voltage rightVoltage) {
    requireMotors();
    if (!engine.hasTankDrive()) {
      throw new IllegalStateException(
          "SimRobot.setTankVoltages(...) needs a robot from TankRobotSimConfig, but this one has"
              + " swerve modules. Use setModuleInputs(...).");
    }
    engine.setTankVoltages(leftVoltage.in(Volts), rightVoltage.in(Volts));
  }

  /**
   * Returns the drive motors connected with {@code RobotSimConfig.withDriveAdapters(...)}.
   *
   * @return front left, front right, back left and back right, or left and right for a tank drive.
   *     Empty if there are none
   */
  public List<HardwareSimulationAdapter> getDriveAdapters() {
    return index == 0 ? engine.hardwareAdapters() : List.of();
  }

  /**
   * Returns how far a drive motor has turned.
   *
   * @param module 0 front left, 1 front right, 2 back left, 3 back right. On a tank drive 0 left, 1
   *     right
   * @return rotor position before the gearbox, not wrapped
   * @throws IllegalStateException if this is not robot 0
   */
  public Angle getDriveRotorPosition(final int module) {
    requireMotors();
    return Radians.of(engine.driveModuleRotorPositionRadians(module));
  }

  /**
   * Returns how fast a drive motor turns.
   *
   * @param module 0 front left, 1 front right, 2 back left, 3 back right. On a tank drive 0 left, 1
   *     right
   * @return rotor velocity before the gearbox
   * @throws IllegalStateException if this is not robot 0
   */
  public AngularVelocity getDriveRotorVelocity(final int module) {
    requireMotors();
    return RadiansPerSecond.of(engine.driveModuleRotorVelocityRadPerSec(module));
  }

  /**
   * Returns the stator current of a drive motor.
   *
   * @param module 0 front left, 1 front right, 2 back left, 3 back right. On a tank drive 0 left, 1
   *     right
   * @return stator current, with the sign of the motor torque
   * @throws IllegalStateException if this is not robot 0
   */
  public Current getDriveStatorCurrent(final int module) {
    requireMotors();
    return Amps.of(engine.driveModuleStatorCurrentAmps(module));
  }

  /**
   * Commands a mechanism motor of a robot from {@code RobotSimConfig.withRobotModel(...)}.
   *
   * <p>The value goes to MuJoCo unchanged, so the actuator in the MJCF decides what it means: a
   * target position for {@code <position>}, a force or torque for {@code <motor>}. That is why it
   * has no unit here. It holds until you change it.
   *
   * @param actuatorName actuator name in the MJCF
   * @param value finite command
   * @throws IllegalArgumentException if the robot has no such actuator or the value is not finite
   */
  public void setMotorCommand(final String actuatorName, final double value) {
    engine.setMotorCommand(actuatorName, value);
  }

  /**
   * Returns the position of a mechanism joint of a robot from {@code
   * RobotSimConfig.withRobotModel(...)}.
   *
   * @param jointName slide or hinge joint name in the MJCF
   * @return position in meters for a slide joint, in radians for a hinge
   * @throws IllegalArgumentException if the robot has no such joint
   */
  public double getJointPosition(final String jointName) {
    return engine.jointPosition(jointName);
  }

  /**
   * Returns the velocity of a mechanism joint of a robot from {@code
   * RobotSimConfig.withRobotModel(...)}.
   *
   * @param jointName slide or hinge joint name in the MJCF
   * @return velocity in m/s for a slide joint, in rad/s for a hinge
   * @throws IllegalArgumentException if the robot has no such joint
   */
  public double getJointVelocity(final String jointName) {
    return engine.jointVelocity(jointName);
  }

  /**
   * Returns the moving parts of a robot from {@code RobotSimConfig.withRobotModel(...)}, in the
   * order of {@link #getComponentPoses()}.
   *
   * <p>These are all bodies below the root body, in the order of the MJCF, or the ones chosen with
   * {@code RobotModel.withComponentBodies(...)}.
   *
   * @return names as written in the MJCF, with an empty string for a body without a name; empty for
   *     the built-in chassis
   */
  public List<String> getComponentBodyNames() {
    return index == 0 ? engine.componentBodyNames() : List.of();
  }

  /**
   * Returns where the moving parts of a robot from {@code RobotSimConfig.withRobotModel(...)} are,
   * as AdvantageScope expects them for the components of a robot model.
   *
   * <p>The poses are relative to {@link #getSimPose3d()}, so driving the robot does not change
   * them.
   *
   * @return one pose per name in {@link #getComponentBodyNames()}, measured from the floor under
   *     the robot; empty for the built-in chassis
   */
  public List<Pose3d> getComponentPoses() {
    if (index != 0) {
      return List.of();
    }
    // getSimPose3d() lowers the robot to the floor. Raising its components as much keeps them in
    // place.
    double originHeight = engine.robotOriginHeightMeters();
    return engine.componentPoses(engine.robotPoseBlueOrigin(index)).stream()
        .map(TelemetryPose::toPose3d)
        .map(
            pose ->
                new Pose3d(
                    pose.getX(), pose.getY(), pose.getZ() + originHeight, pose.getRotation()))
        .toList();
  }

  private void requireSwerve(final String method) {
    if (index == 0 && engine.hasTankDrive()) {
      throw new IllegalStateException(
          "SimRobot."
              + method
              + " is for swerve, but this robot has the tank drive of TankRobotSimConfig. Use"
              + " setTankVoltages(left, right).");
    }
  }

  private void requireMotors() {
    if (index != 0) {
      throw new IllegalStateException(
          "Robot "
              + index
              + " has no drive motors, only robot 0 does. Drive it with"
              + " setFieldRelativeChassisSpeeds(...).");
    }
  }
}
