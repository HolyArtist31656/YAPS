// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.List;
import java.util.Locale;
import org.jspecify.annotations.Nullable;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.SurfaceMaterial;
import yaps.spi.SeasonFieldManifest;

/**
 * Inputs of a {@link YapsWorld} model, and the MJCF generated from them.
 *
 * <p>Every arena shares the same air, carpet and game pieces. A field specification adds compliant
 * structures and gives the robots wheel contacts, so that they can climb ramps.
 *
 * <p>Bodies are written in the order {@link YapsWorld} indexes them: robots, game pieces, flexing
 * field panels, then bodies of the field pack.
 *
 * @param manifest season field dimensions and carpet friction
 * @param stepSeconds physics timestep
 * @param chassisMassKilograms mass of each robot
 * @param centerOfMassHeightMeters height of each robot's center of mass above the carpet
 * @param robotCount number of robots
 * @param tankWheels wheels of the first robot if it has a tank drive, or null
 * @param gamePieceCount number of game pieces
 * @param gamePieceRadiusMeters game piece radius
 * @param gamePieceMassKilograms nominal game piece mass
 * @param obstacles static boxes
 * @param field bending walls, ramps and funnels, or null for four rigid walls
 * @param fieldFragment more MJCF elements for the world body, or an empty string
 * @param solidWalls whether four rigid walls surround the field if no bending ones do
 * @param variation ball-to-ball variation
 * @param seed seed of the variation
 */
record ArenaMjcf(
    SeasonFieldManifest manifest,
    double stepSeconds,
    double chassisMassKilograms,
    double centerOfMassHeightMeters,
    int robotCount,
    @Nullable TankWheels tankWheels,
    int gamePieceCount,
    double gamePieceRadiusMeters,
    double gamePieceMassKilograms,
    List<SeasonFieldManifest.FieldObstacle> obstacles,
    @Nullable ArenaFieldConfig field,
    String fieldFragment,
    boolean solidWalls,
    GamePieceVariationSpec variation,
    long seed) {

  /**
   * Six wheels for the first robot, in place of its four on the usual square.
   *
   * @param axleSpacingMeters distance from the middle axle to the other two
   * @param halfTrackMeters distance of the wheels from the middle of the robot
   * @param radiusMeters wheel radius
   * @param dropMeters how much lower the middle pair is
   */
  record TankWheels(
      double axleSpacingMeters, double halfTrackMeters, double radiusMeters, double dropMeters) {}

  /** Height of a robot body frame above the carpet when all four wheels touch it, as at spawn. */
  static final double RESTING_HEIGHT_METERS = 0.15;

  private static final ProjectileAerodynamicsPreset AIR = ProjectileAerodynamicsPreset.FUEL_SPHERE;

  /** Drag coefficient of a FUEL ball at launch speed, as used by FuelSim. */
  private static final double SPHERE_DRAG_COEFFICIENT = 0.47;

  /**
   * MuJoCo ellipsoid {@code fluidcoef}: blunt drag, slender drag, angular drag, Kutta lift, Magnus
   * lift.
   *
   * <p>MuJoCo leaves the factor 1/2 out of its drag formula, so the blunt value is half the usual
   * drag coefficient. The slender term is zero for a sphere. The angular value converts the spin
   * decay coefficient of {@link ProjectileAerodynamicsPreset}, whose reference is {@code pi r^5},
   * to MuJoCo's {@code (8/15) pi r^5}.
   *
   * <p>The Magnus value is fitted to the range of {@code ProjectileAerodynamicsModel} at 10 m/s.
   * MuJoCo's lift grows linearly with spin while that model saturates, so one value cannot match
   * every spin. This one keeps a 45 degree shot within 2 percent up to 75 rad/s of backspin.
   */
  private static final String SPHERE_FLUID_COEFFICIENTS =
      String.format(
          Locale.ROOT,
          "%.4f %.4f %.6f 0 0.80",
          0.5 * SPHERE_DRAG_COEFFICIENT,
          0.5 * SPHERE_DRAG_COEFFICIENT,
          AIR.spinDecayCoefficient() * 15.0 / 8.0);

  /** Above {@link FieldMaterialPreset#CONTACT_PRIORITY}, so robots keep their own contacts. */
  private static final int ROBOT_PRIORITY = 2;

  /**
   * Traction is applied as a wrench, so the robot's own contacts only push.
   *
   * <p>Do not give them a small friction instead. It makes the pyramidal friction cone nearly flat,
   * and the solver then sometimes stops unconverged when a robot is squeezed between two objects.
   * One such step can throw the robot into the air.
   */
  private static final String ROBOT_CONTACT = "condim=\"1\" priority=\"" + ROBOT_PRIORITY + "\"";

  private static final String WHEELED_ROBOT_CONTACT = ROBOT_CONTACT + " solref=\"0.024 1.0\"";

  // Robot shape without a field specification: one box standing on the carpet.
  private static final double BOX_HALF_WIDTH = 0.35;
  private static final double BOX_HALF_HEIGHT = 0.15;

  // Robot shape on a compliant field: a bumper box carried by four wheel spheres.
  private static final double BUMPER_HALF_WIDTH = 0.42;
  private static final double BUMPER_HALF_HEIGHT = 0.10;
  private static final double BUMPER_CENTER_Z = 0.03;
  private static final double WHEEL_OFFSET = 0.32;

  /** Radius of the wheel contact spheres, which does not follow the configured drive radius. */
  static final double WHEEL_RADIUS = 0.0508;

  private static final double WHEEL_MASS_FRACTION = 0.05;

  /**
   * Returns the moments of inertia of a robot about its center of mass, for a uniform bumper box
   * and four wheels of 5 percent of the mass each, or for a uniform box without wheels.
   *
   * <p>They do not change with the configured center of mass height.
   *
   * @param massKilograms robot mass
   * @param wheeled whether the robot stands on wheel spheres
   * @return roll (equal to pitch) and yaw inertia in kg m^2
   */
  static double[] robotInertia(final double massKilograms, final boolean wheeled) {
    if (!wheeled) {
      double w = BOX_HALF_WIDTH * BOX_HALF_WIDTH;
      double h = BOX_HALF_HEIGHT * BOX_HALF_HEIGHT;
      return new double[] {massKilograms * (w + h) / 3.0, massKilograms * 2.0 * w / 3.0};
    }
    double wheelMass = WHEEL_MASS_FRACTION * massKilograms;
    double boxMass = massKilograms - 4.0 * wheelMass;
    double wheelZ = WHEEL_RADIUS - RESTING_HEIGHT_METERS;
    double centerZ = (boxMass * BUMPER_CENTER_Z + 4.0 * wheelMass * wheelZ) / massKilograms;
    double w = BUMPER_HALF_WIDTH * BUMPER_HALF_WIDTH;
    double h = BUMPER_HALF_HEIGHT * BUMPER_HALF_HEIGHT;
    double wheelSelf = 0.4 * WHEEL_RADIUS * WHEEL_RADIUS;
    double offset = WHEEL_OFFSET * WHEEL_OFFSET;
    double boxLever = BUMPER_CENTER_Z - centerZ;
    double wheelLever = wheelZ - centerZ;
    return new double[] {
      boxMass * ((w + h) / 3.0 + boxLever * boxLever)
          + 4.0 * wheelMass * (wheelSelf + offset + wheelLever * wheelLever),
      boxMass * 2.0 * w / 3.0 + 4.0 * wheelMass * (wheelSelf + 2.0 * offset)
    };
  }

  /** Returns the body name of a built-in robot. */
  static String robotBodyName(final int index) {
    return index == 0 ? "robot_chassis" : "robot_" + index;
  }

  /**
   * Returns the Blue-origin XY spawn positions of up to six robots.
   *
   * @param manifest season field dimensions
   * @return one XY pair per robot slot
   */
  static double[][] spawnPositions(final SeasonFieldManifest manifest) {
    double l = manifest.fieldLengthMeters();
    double hw = 0.5 * manifest.fieldWidthMeters();
    double redX = Math.max(4.0, l - 2.0);
    double southY = Math.max(1.0, hw - 1.8);
    double northY = Math.min(manifest.fieldWidthMeters() - 1.0, hw + 1.8);
    return new double[][] {
      {2.0, hw}, {2.0, southY}, {2.0, northY}, {redX, hw}, {redX, southY}, {redX, northY}
    };
  }

  /**
   * Returns the off-field shelf position of a parked game piece.
   *
   * @param index game piece index
   * @return XYZ position in meters
   */
  static double[] parkingPosition(final int index) {
    return new double[] {
      -42.0 - 0.45 * (index % 20), -42.0 - 0.45 * Math.floorDiv(index, 20), 50.05
    };
  }

  /**
   * Builds the MJCF document.
   *
   * @return MJCF XML string
   */
  String build() {
    StringBuilder xml = new StringBuilder(4096 + 400 * gamePieceCount);
    xml.append(
        String.format(
            Locale.ROOT,
            "<mujoco model=\"yaps_world\"><compiler angle=\"degree\"/>"
                + "<option timestep=\"%.4f\" gravity=\"0 0 -9.80665\" density=\"%.4f\""
                + " viscosity=\"%.3e\" solver=\"Newton\" jacobian=\"sparse\" iterations=\"24\"/>"
                + "<worldbody>",
            stepSeconds,
            AIR.airDensityKgPerCubicMeter(),
            AIR.dynamicViscosityPascalSeconds()));
    appendCarpet(xml);
    if (solidWalls && (field == null || field.perimeter() == null)) {
      appendRigidWalls(xml);
    }
    appendRobots(xml);
    appendObstacles(xml);
    List<GamePieceVariationSpec.Sample> samples = variation.sample(gamePieceCount, seed);
    if (gamePieceCount > 0) {
      appendGamePieces(xml, samples);
    }
    if (field != null) {
      xml.append(field.toMjcf());
    }
    xml.append(fieldFragment);
    xml.append("</worldbody>");
    if (gamePieceCount > 0 && !variation.isNone()) {
      appendCarpetPairs(xml, samples);
    }
    return xml.append("</mujoco>").toString();
  }

  private SurfaceMaterial carpet() {
    return FieldMaterialPreset.FRC_CARPET
        .surface()
        .withSlidingFriction(manifest.carpetFrictionCoefficient());
  }

  private void appendCarpet(final StringBuilder xml) {
    // condim 6 is what gives a rolling ball its resistance.
    xml.append(
        String.format(
            Locale.ROOT,
            "<geom name=\"carpet\" type=\"plane\" size=\"%.2f %.2f 0.1\" condim=\"6\" %s/>",
            manifest.fieldLengthMeters(),
            manifest.fieldWidthMeters(),
            FieldMaterialPreset.contactAttributes(carpet())));
  }

  private void appendRigidWalls(final StringBuilder xml) {
    double l = manifest.fieldLengthMeters();
    double w = manifest.fieldWidthMeters();
    appendWall(xml, "blue", -0.05, 0.5 * w, 0.05, 0.5 * w);
    appendWall(xml, "red", l + 0.05, 0.5 * w, 0.05, 0.5 * w);
    appendWall(xml, "south", 0.5 * l, -0.05, 0.5 * l, 0.05);
    appendWall(xml, "north", 0.5 * l, w + 0.05, 0.5 * l, 0.05);
  }

  private static void appendWall(
      final StringBuilder xml,
      final String side,
      final double x,
      final double y,
      final double halfX,
      final double halfY) {
    xml.append(
        String.format(
            Locale.ROOT,
            "<geom name=\"wall_%s\" type=\"box\" pos=\"%.3f %.3f 0.50\" size=\"%.3f %.3f 0.50\" %s/>",
            side,
            x,
            y,
            halfX,
            halfY,
            FieldMaterialPreset.POLYCARBONATE.contactAttributes()));
  }

  private void appendRobots(final StringBuilder xml) {
    double[][] spawns = spawnPositions(manifest);
    for (int i = 0; i < robotCount; i++) {
      xml.append(
          String.format(
              Locale.ROOT,
              "<body name=\"%s\" pos=\"%.3f %.3f %.3f\"><freejoint/>",
              robotBodyName(i),
              spawns[i][0],
              spawns[i][1],
              RESTING_HEIGHT_METERS));
      double[] inertia = robotInertia(chassisMassKilograms, field != null);
      xml.append(
          String.format(
              Locale.ROOT,
              "<inertial pos=\"0 0 %.6f\" mass=\"%.6f\" diaginertia=\"%.6f %.6f %.6f\"/>",
              centerOfMassHeightMeters - RESTING_HEIGHT_METERS,
              chassisMassKilograms,
              inertia[0],
              inertia[0],
              inertia[1]));
      if (field == null) {
        xml.append(
            String.format(
                Locale.ROOT,
                "<geom type=\"box\" size=\"%.2f %.2f %.2f\" %s/>",
                BOX_HALF_WIDTH,
                BOX_HALF_WIDTH,
                BOX_HALF_HEIGHT,
                ROBOT_CONTACT));
      } else {
        TankWheels tank = i == 0 ? tankWheels : null;
        if (tank != null) {
          appendTankWheels(xml, tank);
        }
        for (double[] corner :
            tank != null ? new double[0][] : new double[][] {{1, 1}, {1, -1}, {-1, 1}, {-1, -1}}) {
          xml.append(
              String.format(
                  Locale.ROOT,
                  "<geom type=\"sphere\" pos=\"%.2f %.2f %.4f\" size=\"%.4f\" %s/>",
                  WHEEL_OFFSET * corner[0],
                  WHEEL_OFFSET * corner[1],
                  WHEEL_RADIUS - RESTING_HEIGHT_METERS,
                  WHEEL_RADIUS,
                  WHEELED_ROBOT_CONTACT));
        }
        xml.append(
            String.format(
                Locale.ROOT,
                "<geom type=\"box\" pos=\"0 0 %.4f\" size=\"%.4f %.4f %.4f\" %s/>",
                BUMPER_CENTER_Z,
                BUMPER_HALF_WIDTH,
                BUMPER_HALF_WIDTH,
                BUMPER_HALF_HEIGHT,
                WHEELED_ROBOT_CONTACT));
      }
      xml.append("</body>");
    }
  }

  private static void appendTankWheels(final StringBuilder xml, final TankWheels wheels) {
    for (int axle = 1; axle >= -1; axle--) {
      for (int side = 1; side >= -1; side -= 2) {
        xml.append(
            String.format(
                Locale.ROOT,
                "<geom type=\"sphere\" pos=\"%.5f %.5f %.5f\" size=\"%.5f\" %s/>",
                axle * wheels.axleSpacingMeters(),
                side * wheels.halfTrackMeters(),
                wheels.radiusMeters()
                    - RESTING_HEIGHT_METERS
                    - (axle == 0 ? wheels.dropMeters() : 0.0),
                wheels.radiusMeters(),
                WHEELED_ROBOT_CONTACT));
      }
    }
  }

  private void appendObstacles(final StringBuilder xml) {
    for (int k = 0; k < obstacles.size(); k++) {
      SeasonFieldManifest.FieldObstacle box = obstacles.get(k);
      xml.append(
          String.format(
              Locale.ROOT,
              "<geom name=\"obs_%d\" type=\"box\" pos=\"%.3f %.3f %.3f\" size=\"%.3f %.3f %.3f\" %s/>",
              k,
              box.centerXMeters(),
              box.centerYMeters(),
              box.centerZMeters(),
              box.halfExtentXMeters(),
              box.halfExtentYMeters(),
              box.halfExtentZMeters(),
              FieldMaterialPreset.ALUMINUM.contactAttributes()));
    }
  }

  private void appendGamePieces(
      final StringBuilder xml, final List<GamePieceVariationSpec.Sample> samples) {
    xml.append(
        String.format(
            Locale.ROOT,
            "<geom name=\"parking_floor\" type=\"box\" pos=\"-50 -50 49.85\" size=\"18 18 0.05\""
                + " priority=\"2\" condim=\"1\" friction=\"0 0 0\" solref=\"0.02 1.0\"/>"));
    double r = gamePieceRadiusMeters;
    double displacedAirKilograms =
        AIR.airDensityKgPerCubicMeter() * (4.0 / 3.0) * Math.PI * r * r * r;
    for (int i = 0; i < gamePieceCount; i++) {
      GamePieceVariationSpec.Sample sample = samples.get(i);
      double mass = gamePieceMassKilograms * sample.massScale();
      double[] parked = parkingPosition(i);
      // gravcomp supplies the buoyancy that MuJoCo's fluid model leaves out. condim 3 between balls
      // keeps large piles fast.
      xml.append(
          String.format(
              Locale.ROOT,
              "<body name=\"fuel_%d\" pos=\"%.3f %.3f %.3f\" gravcomp=\"%.6f\"><freejoint/>"
                  + "<geom name=\"fuel_geom_%d\" type=\"sphere\" size=\"%.4f\" mass=\"%.6f\""
                  + " condim=\"3\" %s fluidshape=\"ellipsoid\" fluidcoef=\"%s\"/></body>",
              i,
              parked[0],
              parked[1],
              parked[2],
              displacedAirKilograms / mass,
              i,
              r,
              mass,
              SurfaceMaterial.FUEL_FOAM
                  .withStiffnessScale(sample.stiffnessScale())
                  .contactAttributes(),
              SPHERE_FLUID_COEFFICIENTS));
    }
  }

  /**
   * Writes one explicit carpet contact per ball. The carpet geom outranks the balls, so without
   * these a ball's own stiffness would not matter on the carpet.
   */
  private void appendCarpetPairs(
      final StringBuilder xml, final List<GamePieceVariationSpec.Sample> samples) {
    xml.append("<contact>");
    SurfaceMaterial nominal = carpet();
    for (int i = 0; i < gamePieceCount; i++) {
      SurfaceMaterial material = nominal.withStiffnessScale(samples.get(i).stiffnessScale());
      xml.append(
          String.format(
              Locale.ROOT,
              "<pair geom1=\"carpet\" geom2=\"fuel_geom_%d\" condim=\"6\""
                  + " friction=\"%.6f %.6f %.6f %.6f %.6f\" solref=\"%s\" solimp=\"%s\"/>",
              i,
              material.slidingFriction(),
              material.slidingFriction(),
              material.torsionalFriction(),
              material.rollingFriction(),
              material.rollingFriction(),
              material.solref(),
              material.solimp()));
    }
    xml.append("</contact>");
  }
}
