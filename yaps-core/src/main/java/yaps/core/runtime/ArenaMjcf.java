// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.List;
import java.util.Locale;
import org.jspecify.annotations.Nullable;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.SurfaceMaterial;
import yaps.spi.SeasonFieldManifest;

/**
 * Inputs of a {@link YapsWorld} model, and the MJCF generated from them.
 *
 * <p>Every arena shares the same air, carpet and game pieces. A field specification adds compliant
 * structures and gives the robots wheel contacts, so that they can climb ramps.
 *
 * <p>Bodies are written in the order {@link YapsWorld} indexes them: robots, game pieces, then
 * flexing field panels.
 *
 * @param manifest season field dimensions and carpet friction
 * @param stepSeconds physics timestep
 * @param chassisMassKilograms mass of each robot
 * @param robotCount number of robots
 * @param gamePieceCount number of game pieces
 * @param gamePieceRadiusMeters game piece radius
 * @param gamePieceMassKilograms nominal game piece mass
 * @param obstacles static boxes
 * @param fieldSpec compliant field, or null for four rigid walls
 * @param variation ball-to-ball variation
 * @param seed seed of the variation
 */
record ArenaMjcf(
    SeasonFieldManifest manifest,
    double stepSeconds,
    double chassisMassKilograms,
    int robotCount,
    int gamePieceCount,
    double gamePieceRadiusMeters,
    double gamePieceMassKilograms,
    List<YapsWorld.ArenaObstacle> obstacles,
    @Nullable ArenaFieldSpec fieldSpec,
    GamePieceVariationSpec variation,
    long seed) {

  /** Height of a robot body frame above the carpet when it is spawned. */
  static final double SPAWN_HEIGHT_METERS = 0.25;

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

  /** Traction is applied as a wrench, so the robot's own contacts are almost frictionless. */
  private static final String ROBOT_CONTACT =
      "friction=\"0.02 0.001 0.0001\" priority=\"" + ROBOT_PRIORITY + "\"";

  private static final String WHEELED_ROBOT_CONTACT = ROBOT_CONTACT + " solref=\"0.024 1.0\"";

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
    if (fieldSpec == null || fieldSpec.perimeter() == null) {
      appendRigidWalls(xml);
    }
    appendRobots(xml);
    appendObstacles(xml);
    List<GamePieceVariationSpec.Sample> samples = variation.sample(gamePieceCount, seed);
    if (gamePieceCount > 0) {
      appendGamePieces(xml, samples);
    }
    if (fieldSpec != null) {
      ArenaFieldSpec.appendMjcfElements(
          xml, fieldSpec, manifest.fieldLengthMeters(), manifest.fieldWidthMeters());
    }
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
              i == 0 ? "robot_chassis" : "robot_" + i,
              spawns[i][0],
              spawns[i][1],
              SPAWN_HEIGHT_METERS));
      if (fieldSpec == null) {
        xml.append(
            String.format(
                Locale.ROOT,
                "<geom type=\"box\" size=\"0.35 0.35 0.15\" mass=\"%.2f\" %s/>",
                chassisMassKilograms,
                ROBOT_CONTACT));
      } else {
        for (double[] corner : new double[][] {{1, 1}, {1, -1}, {-1, 1}, {-1, -1}}) {
          xml.append(
              String.format(
                  Locale.ROOT,
                  "<geom type=\"sphere\" pos=\"%.2f %.2f -0.0992\" size=\"0.0508\" mass=\"%.2f\" %s/>",
                  0.32 * corner[0],
                  0.32 * corner[1],
                  0.05 * chassisMassKilograms,
                  WHEELED_ROBOT_CONTACT));
        }
        xml.append(
            String.format(
                Locale.ROOT,
                "<geom type=\"box\" pos=\"0 0 0.03\" size=\"0.42 0.42 0.10\" mass=\"%.2f\" %s/>",
                0.80 * chassisMassKilograms,
                WHEELED_ROBOT_CONTACT));
      }
      xml.append("</body>");
    }
  }

  private void appendObstacles(final StringBuilder xml) {
    for (int k = 0; k < obstacles.size(); k++) {
      YapsWorld.ArenaObstacle o = obstacles.get(k);
      xml.append(
          String.format(
              Locale.ROOT,
              "<geom name=\"obs_%d\" type=\"box\" pos=\"%.3f %.3f %.3f\" size=\"%.3f %.3f %.3f\" %s/>",
              k,
              0.5 * (o.minX() + o.maxX()),
              0.5 * (o.minY() + o.maxY()),
              0.5 * o.heightMeters(),
              0.5 * (o.maxX() - o.minX()),
              0.5 * (o.maxY() - o.minY()),
              0.5 * o.heightMeters(),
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
