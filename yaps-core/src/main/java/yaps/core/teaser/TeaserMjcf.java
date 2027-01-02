// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.util.Locale;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.SurfaceMaterial;

/** MJCF parts that the scenes share. */
final class TeaserMjcf {

  static final ProjectileAerodynamicsPreset BALL = ProjectileAerodynamicsPreset.FUEL_SPHERE;
  static final double BALL_RADIUS = 0.5 * BALL.diameterMeters();

  /** Robot geoms only push, as in the YAPS arena, because the tire forces come as a wrench. */
  static final String ROBOT_CONTACT = "condim=\"1\" priority=\"2\" solref=\"0.024 1.0\"";

  /** For geoms that are only there to be seen. */
  static final String VISUAL = "contype=\"0\" conaffinity=\"0\" mass=\"0\"";

  /** Drag coefficient of a ball at launch speed, the same as in the YAPS arena. */
  private static final double BALL_DRAG = 0.47;

  private TeaserMjcf() {}

  /**
   * Returns a complete document with carpet, lights and materials.
   *
   * @param camera attributes of the fixed camera
   * @param world more elements for the world body
   * @param rest sections after the world body, or an empty string
   */
  static String document(
      final String sceneId, final String camera, final String world, final String rest) {
    return String.format(
            Locale.ROOT,
            """
            <mujoco model="%s">
              <compiler angle="degree"/>
              <option timestep="%.17g" gravity="0 0 -9.80665" density="%.4f" viscosity="%.3e"
                  solver="Newton" iterations="50"/>
              <visual>
                <global offwidth="3840" offheight="2160"/>
                <quality shadowsize="8192" offsamples="8"/>
                <headlight ambient="0.35 0.35 0.35" diffuse="0.35 0.35 0.35" specular="0 0 0"/>
              </visual>
              <asset>
                <texture name="sky" type="skybox" builtin="gradient" rgb1="0.16 0.19 0.25"
                    rgb2="0.03 0.03 0.05" width="512" height="3072"/>
                <texture name="carpet" type="2d" builtin="checker" rgb1="0.27 0.28 0.30"
                    rgb2="0.24 0.25 0.27" width="512" height="512"/>
                <material name="carpet" texture="carpet" texrepeat="1 1" texuniform="true"/>
                <material name="frame" rgba="0.62 0.65 0.70 1" specular="0.6" shininess="0.6"/>
                <material name="steel" rgba="0.80 0.81 0.84 1" specular="0.8" shininess="0.8"/>
                <material name="dark" rgba="0.12 0.13 0.15 1"/>
                <material name="roller" rgba="0.10 0.62 0.42 1"/>
                <material name="blue" rgba="0.10 0.30 0.85 1"/>
                <material name="red" rgba="0.85 0.13 0.13 1"/>
                <material name="ball" rgba="0.96 0.80 0.10 1"/>
                <material name="clear" rgba="0.75 0.88 1.0 0.25"/>
              </asset>
              <worldbody>
                <light name="key" pos="-3 -4 7" dir="0.4 0.5 -0.8" diffuse="0.7 0.7 0.7"/>
                <light name="fill" pos="4 5 6" dir="-0.4 -0.5 -0.7" diffuse="0.3 0.3 0.35"
                    castshadow="false"/>
                <camera name="teaser" %s/>
                <geom name="carpet" type="plane" size="12 12 0.1" condim="6" material="carpet" %s/>
            """,
            sceneId,
            TeaserSimulation.STEP_SECONDS,
            BALL.airDensityKgPerCubicMeter(),
            BALL.dynamicViscosityPascalSeconds(),
            camera,
            FieldMaterialPreset.FRC_CARPET.contactAttributes())
        + world
        + "  </worldbody>\n"
        + rest
        + "</mujoco>\n";
  }

  /** Returns a foam ball with the drag, lift and contact values of the YAPS arena. */
  static String ball(final String name, final double x, final double y, final double z) {
    double displacedAir = BALL.airDensityKgPerCubicMeter() * BALL.displacedVolumeCubicMeters();
    return String.format(
        Locale.ROOT,
        """
            <body name="%s" pos="%.5f %.5f %.5f" gravcomp="%.6f">
              <freejoint/>
              <geom type="sphere" size="%.5f" mass="%.6f" condim="3" material="ball" %s
                  fluidshape="ellipsoid" fluidcoef="%.4f %.4f %.6f 0 0.80"/>
            </body>
        """,
        name,
        x,
        y,
        z,
        displacedAir / BALL.massKilograms(),
        BALL_RADIUS,
        BALL.massKilograms(),
        SurfaceMaterial.FUEL_FOAM.contactAttributes(),
        0.5 * BALL_DRAG,
        0.5 * BALL_DRAG,
        BALL.spinDecayCoefficient() * 15.0 / 8.0);
  }

  /** Returns a box. */
  static String box(
      final double x,
      final double y,
      final double z,
      final double halfX,
      final double halfY,
      final double halfZ,
      final String attributes) {
    return String.format(
        Locale.ROOT,
        "<geom type=\"box\" pos=\"%.5f %.5f %.5f\" size=\"%.5f %.5f %.5f\" %s/>\n",
        x,
        y,
        z,
        halfX,
        halfY,
        halfZ,
        attributes);
  }

  /** Returns the four wheels of a {@link TractionDrive}. */
  static String wheels() {
    StringBuilder xml = new StringBuilder();
    for (int wheel = 0; wheel < 4; wheel++) {
      double x = (wheel & 1) == 0 ? 1.0 : -1.0;
      double y = (wheel & 2) == 0 ? 1.0 : -1.0;
      xml.append(
          String.format(
              Locale.ROOT,
              "<geom type=\"sphere\" pos=\"%.5f %.5f %.5f\" size=\"%.5f\" material=\"dark\" %s/>\n",
              x * TractionDrive.WHEEL_OFFSET_METERS,
              y * TractionDrive.WHEEL_OFFSET_METERS,
              TractionDrive.WHEEL_RADIUS_METERS,
              TractionDrive.WHEEL_RADIUS_METERS,
              ROBOT_CONTACT));
    }
    return xml.toString();
  }
}
