// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Meters;

import java.nio.charset.StandardCharsets;
import java.security.GeneralSecurityException;
import java.security.MessageDigest;
import java.util.HexFormat;
import java.util.List;
import java.util.regex.MatchResult;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.scene.ArticulatedMechanismMjcfBuilder;
import yaps.core.scene.RobotModel;

/** Verifies {@link ArticulatedMechanismMjcfBuilder#buildRobotModel()} in live MuJoCo. */
final class ArticulatedMechanismRobotModelTest {

  private static final double ORIGIN_HEIGHT_METERS = 0.25;
  private static final double WHEEL_RADIUS_METERS = 0.0508;

  private static ArticulatedMechanismMjcfBuilder chassis(final double massKg) {
    return ArticulatedMechanismMjcfBuilder.create().withChassis(massKg, 0.60, WHEEL_RADIUS_METERS);
  }

  private static ArticulatedMechanismMjcfBuilder withMechanisms(
      final ArticulatedMechanismMjcfBuilder builder) {
    return builder
        .withTendonElevator(1.25, 3.5, 4.0, 0.04)
        .withTurret(2.8, -2.0, 2.5, 0.025)
        .withPivotingArm(3.2, 0.65, -0.35, 1.75, 0.05);
  }

  private static SimWorld open(final RobotModel model) {
    RobotSimConfig robot =
        new RobotSimConfig()
            .withRobotModel(model)
            .withTrackWidth(Meters.of(0.60))
            .withWheelRadius(Meters.of(WHEEL_RADIUS_METERS));
    return new SimWorld(
        new SimWorldConfig(robot).withNativeRequired(true),
        NativeLibraryTestSupport.requireMujoco());
  }

  private static double distanceIn(final RobotModel model, final double seconds) {
    try (SimWorld world = open(model)) {
      double start = world.getSimPose().getX();
      world.setFieldRelativeChassisSpeeds(new ChassisVelocities(-2.0, 0.0, 0.0));
      for (int i = 0; i < Math.round(seconds / 0.02); i++) {
        world.simIterate();
      }
      return start - world.getSimPose().getX();
    }
  }

  private static String sha256(final String text) throws GeneralSecurityException {
    return HexFormat.of()
        .formatHex(
            MessageDigest.getInstance("SHA-256").digest(text.getBytes(StandardCharsets.UTF_8)));
  }

  /** Hashes of the documents from before buildRobotModel() existed. */
  @Test
  void buildMjcfReturnsTheSameTextAsBefore() throws GeneralSecurityException {
    assertEquals(
        "984e66d5d13357c0387ba6d4272d874bb50f5789c101e05fef0f292b043c9b0d",
        sha256(ArticulatedMechanismMjcfBuilder.create().buildMjcf()));
    assertEquals(
        "648e87bf22c44d1a3b051a1669501cc4d0a2c34506a110b6ba08c42dd7bbd74a",
        sha256(
            ArticulatedMechanismMjcfBuilder.create()
                .withChassis(48.0, 0.55, WHEEL_RADIUS_METERS)
                .withEllipticSwerveModules(1.15)
                .buildMjcf()));
    ArticulatedMechanismMjcfBuilder full =
        withMechanisms(chassis(52.0).withEllipticSwerveModules(1.15));
    String before = full.buildMjcf();
    assertEquals(
        "0135318baca8550eb6061ac1c08646bec4eea2665d3d568d3bfe47c09d308b06", sha256(before));
    assertFalse(full.buildRobotModel().mjcfXml().equals(before));
    assertEquals(before, full.buildMjcf());
  }

  @Test
  void theModelNamesItsRootAndOriginHeight() {
    for (ArticulatedMechanismMjcfBuilder builder :
        List.of(chassis(52.0), chassis(52.0).withEllipticSwerveModules(1.15))) {
      RobotModel model = builder.buildRobotModel();
      assertEquals("robot_chassis", model.rootBodyName());
      assertEquals(ORIGIN_HEIGHT_METERS, model.originHeightMeters());
      assertNull(model.assetDirectory());
      assertTrue(
          model.mjcfXml().contains("<body name=\"robot_chassis\" pos=\"2.0 4.0 0.2500\">"),
          model.mjcfXml());
    }
  }

  @Test
  void swerveWheelsStandOnTheCarpetButTouchNothing() {
    String mjcf = chassis(52.0).withEllipticSwerveModules(1.15).buildRobotModel().mjcfXml();
    List<String> wheels =
        Pattern.compile("<geom name=\"swerve_[^>]*/>")
            .matcher(mjcf)
            .results()
            .map(MatchResult::group)
            .toList();
    assertEquals(4, wheels.size());
    for (String wheel : wheels) {
      assertTrue(wheel.contains("contype=\"0\" conaffinity=\"0\""), wheel);
      assertTrue(wheel.contains("mass=\"0.45\""), wheel);
      // 0.0508 m above the carpet, seen from an origin at 0.25 m.
      assertTrue(wheel.contains(" -0.1992\""), wheel);
    }
  }

  @Test
  void theRobotRestsAtItsOriginHeight() {
    for (RobotModel model :
        List.of(
            chassis(52.0).buildRobotModel(),
            chassis(52.0).withEllipticSwerveModules(1.15).buildRobotModel(),
            withMechanisms(chassis(52.0).withEllipticSwerveModules(1.15)).buildRobotModel())) {
      try (SimWorld world = open(model)) {
        for (int i = 0; i < 100; i++) {
          world.simIterate();
          // SimPose3d counts from the carpet under a resting robot.
          assertEquals(0.0, world.getSimPose3d().getZ(), 1.0e-3, "period " + i);
        }
      }
    }
  }

  /** With contact, the friction of the four extra wheels holds the robot in place. */
  @Test
  void swerveWheelsDoNotBrakeTheRobot() {
    // The four wheels weigh 0.45 kg each, so both robots have the same mass.
    double plain = distanceIn(chassis(53.8).buildRobotModel(), 2.0);
    RobotModel elliptic = chassis(52.0).withEllipticSwerveModules(1.15).buildRobotModel();
    assertTrue(plain > 3.0, "plain chassis drove " + plain + " m");
    assertEquals(plain, distanceIn(elliptic, 2.0), 0.02 * plain);

    RobotModel touching =
        RobotModel.fromMjcfString(
                elliptic.mjcfXml().replace(" contype=\"0\" conaffinity=\"0\"/>", "/>"),
                null,
                "robot_chassis")
            .withOriginHeightMeters(ORIGIN_HEIGHT_METERS);
    assertTrue(distanceIn(touching, 2.0) < 0.5 * plain, "contact should brake the robot");
  }

  @Test
  void mechanismsMoveInTheWorld() {
    RobotModel model =
        withMechanisms(chassis(52.0).withEllipticSwerveModules(1.15)).buildRobotModel();
    try (SimWorld world = open(model)) {
      assertEquals(
          List.of("elevator_stage1", "elevator_carriage", "turret", "pivoting_arm"),
          world.getRobot(0).getComponentBodyNames());
      world.getRobot(0).setMotorCommand("turret_motor", 1.0);
      for (int i = 0; i < 25; i++) {
        world.simIterate();
      }
      assertTrue(world.getRobot(0).getJointPosition("turret_yaw") > 0.1);
    }
  }
}
