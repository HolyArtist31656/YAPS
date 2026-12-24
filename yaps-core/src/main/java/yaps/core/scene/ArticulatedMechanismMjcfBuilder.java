// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.Locale;

/**
 * Composable MuJoCo 4.1.0 MJCF builder for articulated FRC robot mechanisms, spatial tendon rigging
 * (cascading/continuous elevators with pulley idlers), pivoting arms/turrets, and 4-module
 * elliptic-cone swerve contact.
 */
public final class ArticulatedMechanismMjcfBuilder {

  private static final String CHASSIS_BODY_NAME = "robot_chassis";
  private static final double ORIGIN_HEIGHT_METERS = 0.25;
  private static final double SWERVE_WHEEL_DROP_METERS = 0.12;

  private double chassisMassKg = 52.0;
  private double trackWidthMeters = 0.60;
  private double wheelRadiusMeters = 0.0508;
  private double carpetFriction = 1.15;
  private boolean ellipticSwerveModules;
  private boolean hasElevator;
  private double elevatorMaxHeightMeters = 1.25;
  private double elevatorStageMassKg = 3.5;
  private double elevatorCarriageMassKg = 4.0;
  private double elevatorArmature = 0.04;
  private boolean hasTurret;
  private double turretMassKg = 2.8;
  private double turretMinRad = -Math.PI;
  private double turretMaxRad = Math.PI;
  private double turretArmature = 0.025;
  private boolean hasArm;
  private double armMassKg = 3.2;
  private double armLengthMeters = 0.65;
  private double armMinRad = -0.35;
  private double armMaxRad = 1.75;
  private double armArmature = 0.05;

  private ArticulatedMechanismMjcfBuilder() {}

  /**
   * Starts a new articulated FRC robot MJCF builder.
   *
   * @return fresh builder instance
   */
  public static ArticulatedMechanismMjcfBuilder create() {
    return new ArticulatedMechanismMjcfBuilder();
  }

  /**
   * Configures base chassis mass and swerve track geometry.
   *
   * @param massKg chassis base mass in kilograms
   * @param trackMeters swerve track width in meters
   * @param wheelRadius wheel radius in meters
   * @return this builder
   */
  public ArticulatedMechanismMjcfBuilder withChassis(
      final double massKg, final double trackMeters, final double wheelRadius) {
    this.chassisMassKg = requirePositive(massKg, "massKg");
    this.trackWidthMeters = requirePositive(trackMeters, "trackMeters");
    this.wheelRadiusMeters = requirePositive(wheelRadius, "wheelRadius");
    return this;
  }

  /**
   * Enables 4-module elliptic-cone swerve wheel contact ({@code cone="elliptic" impratio="10"}).
   *
   * <p>Slip is limited by {@code impratio} rather than the NoSlip solver, because MuJoCo 4.1.0 can
   * return elliptic NoSlip forces outside the friction cone (fixed in 4.2.0).
   *
   * @param frictionCoeff tire-to-carpet friction coefficient
   * @return this builder
   */
  public ArticulatedMechanismMjcfBuilder withEllipticSwerveModules(final double frictionCoeff) {
    this.carpetFriction = requirePositive(frictionCoeff, "frictionCoeff");
    this.ellipticSwerveModules = true;
    return this;
  }

  /**
   * Adds a 2-stage articulated elevator coupled by a MuJoCo 4.1.0 spatial pulley-idler tendon.
   *
   * @param maxHeightMeters maximum vertical travel per stage in meters
   * @param stageMassKg first-stage mass in kilograms
   * @param carriageMassKg carriage mass in kilograms
   * @param armature reflected motor rotor inertia in kg*m^2
   * @return this builder
   */
  public ArticulatedMechanismMjcfBuilder withTendonElevator(
      final double maxHeightMeters,
      final double stageMassKg,
      final double carriageMassKg,
      final double armature) {
    this.hasElevator = true;
    this.elevatorMaxHeightMeters = requirePositive(maxHeightMeters, "maxHeightMeters");
    this.elevatorStageMassKg = requirePositive(stageMassKg, "stageMassKg");
    this.elevatorCarriageMassKg = requirePositive(carriageMassKg, "carriageMassKg");
    this.elevatorArmature = requireNonNegative(armature, "armature");
    return this;
  }

  /**
   * Adds a yaw-axis articulated turret mounted above the chassis or elevator carriage.
   *
   * @param massKg turret mass in kilograms
   * @param minRad lower yaw travel limit in radians
   * @param maxRad upper yaw travel limit in radians
   * @param armature reflected motor armature in kg*m^2
   * @return this builder
   */
  public ArticulatedMechanismMjcfBuilder withTurret(
      final double massKg, final double minRad, final double maxRad, final double armature) {
    this.hasTurret = true;
    this.turretMassKg = requirePositive(massKg, "massKg");
    if (!Double.isFinite(minRad) || !Double.isFinite(maxRad) || maxRad <= minRad) {
      throw new IllegalArgumentException("turret limits must satisfy maxRad > minRad");
    }
    this.turretMinRad = minRad;
    this.turretMaxRad = maxRad;
    this.turretArmature = requireNonNegative(armature, "armature");
    return this;
  }

  /**
   * Adds a pitch-axis pivoting arm attached to the chassis, elevator carriage, or turret.
   *
   * @param massKg arm mass in kilograms
   * @param lengthMeters arm link length in meters
   * @param minRad lower pitch angle limit in radians
   * @param maxRad upper pitch angle limit in radians
   * @param armature reflected motor armature in kg*m^2
   * @return this builder
   */
  public ArticulatedMechanismMjcfBuilder withPivotingArm(
      final double massKg,
      final double lengthMeters,
      final double minRad,
      final double maxRad,
      final double armature) {
    this.hasArm = true;
    this.armMassKg = requirePositive(massKg, "massKg");
    this.armLengthMeters = requirePositive(lengthMeters, "lengthMeters");
    if (!Double.isFinite(minRad) || !Double.isFinite(maxRad) || maxRad <= minRad) {
      throw new IllegalArgumentException("arm limits must satisfy maxRad > minRad");
    }
    this.armMinRad = minRad;
    this.armMaxRad = maxRad;
    this.armArmature = requireNonNegative(armature, "armature");
    return this;
  }

  /**
   * Builds a complete MuJoCo 4.1.0 MJCF XML document containing the configured chassis, swerve
   * wheel contact geoms, articulated sub-bodies, spatial tendons, and actuators.
   *
   * @return valid MuJoCo 4.1.0 MJCF XML string
   */
  public String buildMjcf() {
    return ellipticSwerveModules
        ? writeMjcf(wheelRadiusMeters + SWERVE_WHEEL_DROP_METERS, -SWERVE_WHEEL_DROP_METERS, "")
        : writeMjcf(ORIGIN_HEIGHT_METERS, 0.0, "");
  }

  /**
   * Builds the same robot for {@code RobotSimConfig.withRobotModel(...)}.
   *
   * <p>Use this instead of passing {@link #buildMjcf()} to {@link RobotModel#fromMjcfString}. The
   * origin of the chassis is 0.25 m above the carpet, with and without swerve modules, and the
   * model says so. With the default height of 0 m, the chassis would start inside the carpet.
   *
   * <p>The simulation world adds its own wheels and computes their grip. The wheels from {@link
   * #withEllipticSwerveModules} therefore keep their mass and stand on the carpet, but touch
   * nothing, and their friction has no effect.
   *
   * <p>The world does not read the track width and the wheel radius of {@link #withChassis}. Give
   * {@code RobotSimConfig} the same values.
   *
   * @return robot model with the root body {@code "robot_chassis"}
   */
  public RobotModel buildRobotModel() {
    String mjcf =
        writeMjcf(
            ORIGIN_HEIGHT_METERS,
            wheelRadiusMeters - ORIGIN_HEIGHT_METERS,
            " contype=\"0\" conaffinity=\"0\"");
    return RobotModel.fromMjcfString(mjcf, null, CHASSIS_BODY_NAME)
        .withOriginHeightMeters(ORIGIN_HEIGHT_METERS);
  }

  /**
   * Writes the MJCF document.
   *
   * @param chassisZ height of the chassis origin above the carpet in meters
   * @param wheelZ height of the wheel centers above the chassis origin in meters
   * @param wheelAttributes more attributes for the wheels, with a leading space, or nothing
   */
  private String writeMjcf(
      final double chassisZ, final double wheelZ, final String wheelAttributes) {
    double halfTrack = 0.5 * trackWidthMeters;
    StringBuilder xml = new StringBuilder(2048);
    xml.append("<mujoco model=\"yaps_articulated_robot\">");
    // Joint ranges below are in radians. MJCF reads them as degrees unless told otherwise.
    xml.append("<compiler angle=\"radian\"/>");
    if (ellipticSwerveModules) {
      xml.append(
          "<option timestep=\"0.001\" gravity=\"0 0 -9.80665\""
              + " cone=\"elliptic\" impratio=\"10\"/>");
    } else {
      xml.append("<option timestep=\"0.001\" gravity=\"0 0 -9.80665\"/>");
    }
    xml.append("<worldbody>");
    xml.append(
        String.format(
            Locale.ROOT,
            "<geom name=\"carpet\" type=\"plane\" size=\"16.54 8.21 0.1\""
                + " condim=\"4\" friction=\"%.2f 0.01 0.0005\"/>",
            carpetFriction));
    xml.append(
        String.format(
            Locale.ROOT,
            "<body name=\"%s\" pos=\"2.0 4.0 %.4f\"><freejoint/>"
                + "<geom name=\"chassis_frame\" type=\"box\" size=\"0.35 0.35 0.10\" mass=\"%.2f\""
                + " friction=\"0.02 0.001 0.0001\"/>",
            CHASSIS_BODY_NAME,
            chassisZ,
            chassisMassKg));
    if (ellipticSwerveModules) {
      double[][] corners = {
        {halfTrack, halfTrack},
        {halfTrack, -halfTrack},
        {-halfTrack, halfTrack},
        {-halfTrack, -halfTrack}
      };
      String[] names = {"swerve_fl", "swerve_fr", "swerve_bl", "swerve_br"};
      for (int i = 0; i < 4; i++) {
        xml.append(
            String.format(
                Locale.ROOT,
                "<geom name=\"%s\" type=\"sphere\" pos=\"%.4f %.4f %.4f\" size=\"%.4f\""
                    + " mass=\"0.45\" condim=\"4\" friction=\"%.2f 0.01 0.0005\" priority=\"1\"%s/>",
                names[i],
                corners[i][0],
                corners[i][1],
                wheelZ,
                wheelRadiusMeters,
                carpetFriction,
                wheelAttributes));
      }
    }
    if (hasElevator) {
      xml.append("<site name=\"elev_base_site\" pos=\"0.0 0.0 0.10\" size=\"0.01\"/>");
      xml.append(
          String.format(
              Locale.ROOT,
              "<body name=\"elevator_stage1\" pos=\"0.0 0.0 0.15\">"
                  + "<joint name=\"elevator_stage1_slide\" type=\"slide\" axis=\"0 0 1\""
                  + " limited=\"true\" range=\"0 %.3f\" armature=\"%.4f\" damping=\"2.0\"/>"
                  + "<geom name=\"stage1_rails\" type=\"box\" size=\"0.05 0.18 0.35\" mass=\"%.2f\""
                  + " contype=\"0\" conaffinity=\"0\"/>"
                  + "<geom name=\"elev_idler_top\" type=\"cylinder\" pos=\"0.06 0.0 0.35\""
                  + " size=\"0.02 0.02\" contype=\"0\" conaffinity=\"0\"/>"
                  + "<body name=\"elevator_carriage\" pos=\"0.0 0.0 0.05\">"
                  + "<joint name=\"elevator_carriage_slide\" type=\"slide\" axis=\"0 0 1\""
                  + " limited=\"true\" range=\"0 %.3f\" armature=\"%.4f\" damping=\"1.5\"/>"
                  + "<geom name=\"carriage_body\" type=\"box\" size=\"0.08 0.16 0.08\" mass=\"%.2f\""
                  + " contype=\"0\" conaffinity=\"0\"/>"
                  + "<site name=\"elev_carriage_site\" pos=\"0.0 0.0 0.0\" size=\"0.01\"/>",
              elevatorMaxHeightMeters,
              elevatorArmature,
              elevatorStageMassKg,
              elevatorMaxHeightMeters,
              elevatorArmature * 0.5,
              elevatorCarriageMassKg));
    }
    if (hasTurret) {
      xml.append(
          String.format(
              Locale.ROOT,
              "<body name=\"turret\" pos=\"0.0 0.0 0.12\">"
                  + "<joint name=\"turret_yaw\" type=\"hinge\" axis=\"0 0 1\""
                  + " limited=\"true\" range=\"%.4f %.4f\" armature=\"%.4f\" damping=\"0.4\"/>"
                  + "<geom name=\"turret_ring\" type=\"cylinder\" size=\"0.14 0.04\" mass=\"%.2f\""
                  + " contype=\"0\" conaffinity=\"0\"/>",
              turretMinRad,
              turretMaxRad,
              turretArmature,
              turretMassKg));
    }
    if (hasArm) {
      double halfLen = 0.5 * armLengthMeters;
      xml.append(
          String.format(
              Locale.ROOT,
              "<body name=\"pivoting_arm\" pos=\"0.0 0.0 0.08\">"
                  + "<joint name=\"arm_pitch\" type=\"hinge\" axis=\"0 1 0\""
                  + " limited=\"true\" range=\"%.4f %.4f\" armature=\"%.4f\" damping=\"0.6\"/>"
                  + "<geom name=\"arm_beam\" type=\"capsule\" fromto=\"0 0 0 %.4f 0 0\""
                  + " size=\"0.03\" mass=\"%.2f\" contype=\"0\" conaffinity=\"0\"/>"
                  + "<site name=\"arm_tip\" pos=\"%.4f 0 0\" size=\"0.015\"/>"
                  + "</body>",
              armMinRad,
              armMaxRad,
              armArmature,
              armLengthMeters,
              armMassKg,
              halfLen * 2.0));
    }
    if (hasTurret) {
      xml.append("</body>");
    }
    if (hasElevator) {
      xml.append("</body></body>");
    }
    xml.append("</body></worldbody>");
    if (hasElevator) {
      xml.append(
          "<tendon><spatial name=\"elevator_rigging\" damping=\"1.0\">"
              + "<site site=\"elev_base_site\"/>"
              + "<geom geom=\"elev_idler_top\"/>"
              + "<site site=\"elev_carriage_site\"/>"
              + "</spatial></tendon>");
    }
    if (hasElevator || hasTurret || hasArm) {
      xml.append("<actuator>");
      if (hasElevator) {
        xml.append(
            "<motor name=\"elevator_motor\" tendon=\"elevator_rigging\""
                + " gear=\"1.0\" ctrllimited=\"true\" ctrlrange=\"-150 150\"/>");
      }
      if (hasTurret) {
        xml.append(
            "<motor name=\"turret_motor\" joint=\"turret_yaw\""
                + " gear=\"1.0\" ctrllimited=\"true\" ctrlrange=\"-20 20\"/>");
      }
      if (hasArm) {
        xml.append(
            "<motor name=\"arm_motor\" joint=\"arm_pitch\""
                + " gear=\"1.0\" ctrllimited=\"true\" ctrlrange=\"-60 60\"/>");
      }
      xml.append("</actuator>");
    }
    xml.append("</mujoco>");
    return xml.toString();
  }

  private static double requirePositive(final double value, final String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and > 0");
    }
    return value;
  }

  private static double requireNonNegative(final double value, final String name) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw new IllegalArgumentException(name + " must be finite and >= 0");
    }
    return value;
  }
}
