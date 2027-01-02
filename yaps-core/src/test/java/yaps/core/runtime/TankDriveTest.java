// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Voltage;
import yaps.core.config.RobotSimConfig;
import yaps.core.config.TankRobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.FieldOrigin;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.RobotModel;
import yaps.spi.HardwareSimulationAdapter;

/** Verifies how a robot from {@link TankRobotSimConfig} shares its weight, drives and turns. */
@SuppressWarnings("deprecation") // The engine still uses RobotSimulationConfig.
final class TankDriveTest {

  private static final double MASS = 42.0;
  private static final double WEIGHT = MASS * 9.80665;
  private static final double WHEEL_RADIUS = 0.0762;
  private static final double GEARING = 8.45;
  private static final int LEFT = TankDriveModel.LEFT;
  private static final int RIGHT = TankDriveModel.RIGHT;

  private static TankRobotSimConfig robot() {
    return new TankRobotSimConfig().withMass(Kilograms.of(MASS));
  }

  private static TankDriveModel model(final TankRobotSimConfig robot) {
    var config = robot.toImmutableConfig();
    return new TankDriveModel(
        config, robot.toDriveLayout(), DriveChassis.builtIn(config, true), List.of(), 22.0);
  }

  private static SimWorld headless(final RobotSimConfig robot) {
    return new SimWorld(new SimWorldConfig(robot).withHeadless(true));
  }

  private static SimWorld inMujoco(final RobotSimConfig robot) {
    NativeLibraryTestSupport.requireMujoco();
    return new SimWorld(new SimWorldConfig(robot).withNativeRequired(true));
  }

  private static void drive(
      final SimWorld world, final double left, final double right, final int periods) {
    world.getRobot(0).setTankVoltages(Volts.of(left), Volts.of(right));
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
  }

  /** Turns in place for 1.5 s and returns the speed at the end, positive to the left. */
  private static double spinRadPerSec(final SimWorld world, final double volts) {
    drive(world, -volts, volts, 74);
    Rotation2d before = world.getSimPose().getRotation();
    drive(world, -volts, volts, 1);
    return world.getSimPose().getRotation().minus(before).getRadians() / 0.02;
  }

  /** Returns the speed over the last robot period, in the robot frame at its end. */
  private static double[] speedOverOnePeriod(
      final SimWorld world, final double left, final double right) {
    Pose2d before = world.getSimPose();
    drive(world, left, right, 1);
    Pose2d after = world.getSimPose();
    var moved =
        after
            .getTranslation()
            .minus(before.getTranslation())
            .rotateBy(after.getRotation().unaryMinus());
    return new double[] {moved.getX() / 0.02, moved.getY() / 0.02};
  }

  @Test
  void theMiddleWheelsCarryMoreByTheForceThatSquashesTheDrop() {
    TankDriveModel drive = model(robot());
    drive.computeLoads(0.0, 0.0);
    double outer = drive.loadNewtons(LEFT, 0);
    assertEquals(34_000.0 * 0.00178, drive.loadNewtons(LEFT, 1) - outer, 1.0e-9);
    assertEquals(outer, drive.loadNewtons(LEFT, 2), 1.0e-9);

    TankDriveModel level = model(robot().withCenterDrop(Millimeters.of(0.0)));
    level.computeLoads(0.0, 0.0);
    for (int axle = 0; axle < 3; axle++) {
      assertEquals(WEIGHT / 6.0, level.loadNewtons(RIGHT, axle), 1.0e-9);
    }
  }

  @Test
  void hardWheelsStandOnTheMiddlePairAlone() {
    TankDriveModel drive = model(robot().withTreadStiffness(1.0e6));
    drive.computeLoads(0.0, 0.0);
    assertEquals(WEIGHT / 2.0, drive.loadNewtons(LEFT, 1), 1.0e-9);
    assertEquals(0.0, drive.loadNewtons(LEFT, 0));
    assertEquals(0.0, drive.loadNewtons(LEFT, 2));
  }

  @Test
  void theWheelsAlwaysCarryTheWholeWeightAndNeverPull() {
    for (double stiffness : new double[] {5.0, 34.0, 1.0e6}) {
      TankDriveModel drive = model(robot().withTreadStiffness(stiffness));
      for (double forward = -30.0; forward <= 30.0; forward += 1.5) {
        for (double left = -30.0; left <= 30.0; left += 1.5) {
          drive.computeLoads(forward, left);
          double sum = 0.0;
          for (int side = 0; side < 2; side++) {
            for (int axle = 0; axle < 3; axle++) {
              double load = drive.loadNewtons(side, axle);
              assertTrue(load >= -1.0e-9, "load " + load + " at " + forward + ", " + left);
              sum += load;
            }
          }
          assertEquals(WEIGHT, sum, 1.0e-6);
        }
      }
    }
  }

  @Test
  void loadMovesToTheRearAndToTheOutsideOfATurn() {
    TankDriveModel drive = model(robot());
    drive.computeLoads(3.0, 0.0);
    assertTrue(drive.loadNewtons(LEFT, 2) > drive.loadNewtons(LEFT, 0) + 10.0);
    drive.computeLoads(0.0, 3.0);
    assertTrue(drive.loadNewtons(RIGHT, 1) > drive.loadNewtons(LEFT, 1) + 10.0);
  }

  /** Solves the motor equations by hand and compares the speed. */
  @Test
  void theTopSpeedIsThatOfFourCimsAndTheGearbox() {
    for (boolean mujoco : new boolean[] {false, true}) {
      try (SimWorld world = mujoco ? inMujoco(robot()) : headless(robot())) {
        drive(world, 12.0, 12.0, 150);
        double[] speed = speedOverOnePeriod(world, 12.0, 12.0);
        double battery = world.getBatteryVoltage().in(Volts);
        // Torque falls in a line from 2.42 N*m at rest to zero at 5310 rpm, both at 12 V.
        double freeSpeed = 5310.0 * 2.0 * Math.PI / 60.0 * battery / 12.0;
        double stallForce = 4.0 * 2.42 * battery / 12.0 * GEARING / WHEEL_RADIUS;
        double freeMetersPerSecond = freeSpeed / GEARING * WHEEL_RADIUS;
        double expected = stallForce / (18.0 + stallForce / freeMetersPerSecond);
        assertEquals(expected, speed[0], 0.03 * expected, "MuJoCo " + mujoco);
        assertEquals(0.0, speed[1], 0.01);
        assertTrue(battery < 12.0, "battery " + battery);
        double rotor = world.getRobot(0).getDriveRotorVelocity(LEFT).in(RadiansPerSecond);
        assertEquals(speed[0] / WHEEL_RADIUS * GEARING, rotor, 0.01 * rotor);
      }
    }
  }

  @Test
  void aLowerMiddlePairAndHardWheelsMakeTurningEasier() {
    try (SimWorld level = inMujoco(robot().withCenterDrop(Millimeters.of(0.0)));
        SimWorld drop = inMujoco(robot());
        SimWorld hard = inMujoco(robot().withTreadStiffness(1.0e6))) {
      double levelSpin = spinRadPerSec(level, 6.0);
      double dropSpin = spinRadPerSec(drop, 6.0);
      double hardSpin = spinRadPerSec(hard, 6.0);
      assertTrue(levelSpin > 0.5, "level " + levelSpin);
      assertTrue(dropSpin > 1.3 * levelSpin, "drop " + dropSpin + ", level " + levelSpin);
      assertTrue(hardSpin > 1.2 * dropSpin, "hard " + hardSpin + ", drop " + dropSpin);
    }
  }

  @Test
  void theMiddlePairCannotHangLowerThanTheWheelRadius() {
    String message =
        String.valueOf(
            assertThrows(
                    RobotSimConfigurationException.class,
                    () -> headless(robot().withCenterDrop(Millimeters.of(200.0))))
                .getMessage());
    assertTrue(message.contains("below the wheel radius"), message);
  }

  @Test
  void leftAndRightTurnsMirrorEachOther() {
    try (SimWorld left = headless(robot());
        SimWorld right = headless(robot())) {
      double toLeft = spinRadPerSec(left, 6.0);
      assertTrue(toLeft > 0.5, "left " + toLeft);
      assertEquals(-toLeft, spinRadPerSec(right, -6.0), 1.0e-6 * toLeft);
    }
  }

  @Test
  void aTurnAtSpeedSlidesALittleToTheOutside() {
    try (SimWorld world = inMujoco(robot())) {
      drive(world, 8.0, 8.0, 50);
      drive(world, 3.0, 10.0, 40);
      double[] speed = speedOverOnePeriod(world, 3.0, 10.0);
      double slide = Math.toDegrees(Math.atan2(speed[1], speed[0]));
      assertTrue(speed[0] > 1.0, "forward " + speed[0]);
      assertTrue(slide < -1.0 && slide > -20.0, "slide " + slide + " deg");
    }
  }

  /** A pushed robot that slides sideways is held by the full grip of its six wheels. */
  @Test
  void slidingSidewaysMeetsTheGripOfAllWheels() {
    TankRobotSimConfig robot = robot();
    TankDriveModel drive = model(robot);
    ChassisState state = new ChassisState();
    state.z = ArenaMjcf.RESTING_HEIGHT_METERS;
    state.qw = 1.0;
    state.vy = 2.0;
    drive.step(state, 12.0, 1.0, true, 0.001);
    double grip = robot.getWheel().staticFrictionLateral() * WEIGHT;
    assertEquals(-grip, drive.forceY(), 1.0e-6 * grip);
    assertEquals(0.0, drive.torqueZ(), 1.0e-9);
  }

  /** The wheels of a side turn together, so the middle one pushes for those that slide. */
  @Test
  void driveForceOfSlidingWheelsGoesToThoseWithGrip() {
    TankDriveModel drive = model(robot());
    ChassisState state = new ChassisState();
    state.z = ArenaMjcf.RESTING_HEIGHT_METERS;
    state.qw = 1.0;
    state.wz = 1.0;
    drive.setVoltage(LEFT, 1.0);
    drive.setVoltage(RIGHT, 1.0);
    drive.step(state, 12.0, 1.0, true, 0.001);
    double amps = 2.0 * (drive.statorCurrentAmps(LEFT) + drive.statorCurrentAmps(RIGHT));
    double expected = amps * 2.42 / 133.0 * GEARING / WHEEL_RADIUS;
    assertTrue(expected > 50.0, "expected " + expected);
    assertEquals(expected, drive.forceX(), 0.02 * expected);
  }

  @Test
  void aRobotWithItsWeightOffCenterPullsToThatSide() {
    NativeLibraryTestSupport.requireMujoco();
    for (double y : new double[] {-0.04, 0.0, 0.04}) {
      RobotModel model =
          RobotModel.fromMjcfString(
              """
              <mujoco>
                <worldbody>
                  <body name="robot">
                    <freejoint/>
                    <inertial pos="0 %f 0.2" mass="42" diaginertia="2 2 3"/>
                    <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.15"/>
                  </body>
                </worldbody>
              </mujoco>
              """
                  .formatted(y),
              null,
              "robot");
      try (SimWorld world = inMujoco(robot().withRobotModel(model))) {
        Rotation2d start = world.getSimPose().getRotation();
        drive(world, 12.0, 12.0, 50);
        double turned = world.getSimPose().getRotation().minus(start).getDegrees();
        assertEquals(Math.signum(y), Math.abs(turned) < 0.1 ? 0.0 : Math.signum(turned));
        assertTrue(Math.abs(turned) < 10.0, "turned " + turned);
      }
    }
  }

  @Test
  void otherRobotsStillTakeChassisSpeeds() {
    NativeLibraryTestSupport.requireMujoco();
    try (SimWorld world =
        new SimWorld(new SimWorldConfig(robot()).withRobotCount(2).withNativeRequired(true))) {
      Pose2d start = world.getRobot(1).getSimPose();
      world.getRobot(1).setFieldRelativeChassisSpeeds(new ChassisVelocities(0.0, 1.0, 0.0));
      drive(world, 0.0, 0.0, 25);
      assertTrue(world.getRobot(1).getSimPose().getY() > start.getY() + 0.1);
    }
  }

  private static void assertPointsTo(final String hint, final Executable call) {
    String message = String.valueOf(assertThrows(IllegalStateException.class, call).getMessage());
    assertTrue(message.contains(hint), message);
  }

  @Test
  void swerveCommandsPointToTheTankCommandAndTheOtherWayRound() {
    Rotation2d zero = Rotation2d.ZERO;
    Voltage volts = Volts.of(1.0);
    try (SimWorld tank = headless(robot());
        SimWorld swerve = headless(new RobotSimConfig())) {
      SimRobot robot = tank.getRobot(0);
      String hint = "setTankVoltages(left, right)";
      assertPointsTo(
          hint, () -> tank.setFieldRelativeChassisSpeeds(new ChassisVelocities(1.0, 0.0, 0.0)));
      assertPointsTo(hint, () -> robot.setModuleAngles(zero, zero, zero, zero));
      assertPointsTo(
          hint, () -> robot.setModuleInputs(volts, volts, volts, volts, zero, zero, zero, zero));
      assertThrows(IllegalArgumentException.class, () -> robot.getDriveRotorVelocity(2));
      assertPointsTo(
          "setModuleInputs(...)", () -> swerve.getRobot(0).setTankVoltages(volts, volts));
    }
  }

  @Test
  void fourSwerveMotorsAreRejected() {
    HardwareSimulationAdapter motor = new FixedMotor(3.0);
    String message =
        String.valueOf(
            assertThrows(
                    RobotSimConfigurationException.class,
                    () -> robot().withDriveAdapters(motor, motor, motor, motor))
                .getMessage());
    assertTrue(message.contains("withDriveAdapters(left, right)"), message);
  }

  private static final double BUMP_X = 6.0;
  private static final double BUMP_HEIGHT = 0.165;

  /** A Bump as on the 2026 field, wide enough for any angle and half a field away from walls. */
  private static SimWorldConfig withBump(final TankRobotSimConfig robot, final double width) {
    var ramp =
        new ArenaFieldConfig.FieldRamp(
            "bump", BUMP_X, 4.0, 1.12, width, BUMP_HEIGHT, FieldMaterialPreset.HDPE);
    return new SimWorldConfig(robot)
        .withField(new ArenaFieldConfig(16.54, 8.07, null, List.of(ramp), List.of(), List.of()))
        .withFieldOrigin(FieldOrigin.BLUE)
        .withNativeRequired(true);
  }

  /** The box of the built-in robot as a CAD robot, with its frame 6 cm above the carpet. */
  private static RobotModel cadBox() {
    return RobotModel.fromMjcfString(
        """
        <mujoco>
          <worldbody>
            <body name="robot">
              <freejoint/>
              <inertial pos="0 0 0.2" mass="42" diaginertia="2 2 3"/>
              <geom type="box" size="0.38 0.38 0.05" pos="0 0 0.15"/>
            </body>
          </worldbody>
        </mujoco>
        """,
        null,
        "robot");
  }

  /** Without a middle pair in the air or inside the plastic, the crest lifts the robot. */
  @Test
  void theMiddleWheelsCarryTheRobotOverABump() {
    NativeLibraryTestSupport.requireMujoco();
    for (boolean cad : new boolean[] {false, true}) {
      for (double yaw : new double[] {0.0, Math.PI}) {
        TankRobotSimConfig robot = cad ? robot().withRobotModel(cadBox()) : robot();
        try (SimWorld world = new SimWorld(withBump(robot, 1.85))) {
          double side = yaw == 0.0 ? -1.0 : 1.0;
          world.setSimPose(new Pose2d(BUMP_X + 1.5 * side, 4.0, new Rotation2d(yaw)));
          double highest = 0.0;
          for (int i = 0; i < 200; i++) {
            drive(world, 3.0, 3.0, 1);
            highest = Math.max(highest, world.getSimPose3d().getZ());
          }
          String run = "cad " + cad + ", yaw " + yaw;
          assertTrue((world.getSimPose().getX() - BUMP_X) * side < -1.0, run);
          assertEquals(BUMP_HEIGHT, highest, 0.02, run);
          assertEquals(4.0, world.getSimPose().getY(), 0.05, run);
          assertEquals(0.0, world.getSimPose3d().getZ(), 0.01, run);
        }
      }
    }
  }

  @Test
  void onTheCrestTheMiddleWheelsPushTheRobot() {
    TankRobotSimConfig robot = robot();
    var config = robot.toImmutableConfig();
    TankDriveModel drive =
        new TankDriveModel(
            config,
            robot.toDriveLayout(),
            DriveChassis.builtIn(config, true),
            withBump(robot, 1.85).toWorldSetup().ramps(),
            22.0);
    ChassisState state = new ChassisState();
    state.x = BUMP_X;
    state.y = 4.0;
    state.z = BUMP_HEIGHT + ArenaMjcf.RESTING_HEIGHT_METERS;
    state.qw = 1.0;
    drive.setVoltage(LEFT, 2.0);
    drive.setVoltage(RIGHT, 2.0);
    drive.step(state, 12.0, 1.0, false, 0.001);
    assertEquals(WEIGHT / 2.0, drive.loadNewtons(LEFT, 1), 0.01 * WEIGHT);
    assertEquals(0.0, drive.loadNewtons(LEFT, 0), 0.01 * WEIGHT);
    assertTrue(drive.forceX() > 50.0, "force " + drive.forceX());

    state.x = BUMP_X - 3.0;
    state.z = ArenaMjcf.RESTING_HEIGHT_METERS;
    drive.clearMotion();
    drive.step(state, 12.0, 1.0, false, 0.001);
    double onCarpet = drive.loadNewtons(LEFT, 1);
    drive.computeLoads(0.0, 0.0);
    assertEquals(drive.loadNewtons(LEFT, 1), onCarpet, 1.0e-9);
  }

  /** One side climbs the end of a Bump and the other stays on the carpet. */
  @Test
  void aBumpUnderOneSideTiltsTheRobotButDoesNotThrowIt() {
    NativeLibraryTestSupport.requireMujoco();
    try (SimWorld world = new SimWorld(withBump(robot(), 1.85))) {
      world.setSimPose(new Pose2d(BUMP_X - 1.5, 4.0 + 0.925, Rotation2d.ZERO));
      double tilt = 0.0;
      double highest = 0.0;
      for (int i = 0; i < 150; i++) {
        drive(world, 5.0, 5.0, 1);
        tilt = Math.max(tilt, Math.abs(world.getSimPose3d().getRotation().getX()));
        highest = Math.max(highest, world.getSimPose3d().getZ());
      }
      assertTrue(Math.toDegrees(tilt) > 5.0 && Math.toDegrees(tilt) < 30.0, "tilt " + tilt);
      assertTrue(highest < 0.2, "height " + highest);
    }
  }

  @Test
  void theSeasonFieldTakesATankDrive() {
    for (boolean headless : new boolean[] {false, true}) {
      if (!headless) {
        NativeLibraryTestSupport.requireMujoco();
      }
      var config = new SimWorldConfig(robot()).withSeasonField("rebuilt").withHeadless(headless);
      try (SimWorld world = new SimWorld(config)) {
        Pose2d start = world.getSimPose();
        drive(world, 6.0, 6.0, 25);
        assertTrue(world.getSimPose().getTranslation().getDistance(start.getTranslation()) > 0.2);
      }
    }
  }

  @Test
  void motorsOfTheConfigDriveTheirOwnSide() {
    FixedMotor left = new FixedMotor(2.0);
    FixedMotor right = new FixedMotor(6.0);
    try (SimWorld world = headless(robot().withDriveAdapters(left, right))) {
      Rotation2d start = world.getSimPose().getRotation();
      for (int i = 0; i < 50; i++) {
        world.simIterate();
      }
      assertTrue(world.getSimPose().getRotation().minus(start).getDegrees() > 5.0);
      assertEquals(250, left.updates);
      assertTrue(right.velocity > left.velocity + 10.0, right.velocity + " " + left.velocity);
    }
  }

  /** A motor controller with a constant voltage. */
  private static final class FixedMotor implements HardwareSimulationAdapter {
    private final double volts;
    private int updates;
    private double velocity;

    private FixedMotor(final double volts) {
      this.volts = volts;
    }

    @Override
    public String adapterName() {
      return "motor";
    }

    @Override
    public double readCommandedOutput(final double timeSeconds) {
      return volts;
    }

    @Override
    public void publishPhysicsState(
        final double position, final double newVelocity, final double busVolts, final double amps) {
      updates++;
      velocity = newVelocity;
    }
  }
}
