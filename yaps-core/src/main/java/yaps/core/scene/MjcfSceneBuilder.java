// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import org.jspecify.annotations.Nullable;

/**
 * Fluent programmatic MJCF XML scene builder producing deterministic MuJoCo models for FRC fields,
 * dynamic game pieces, and Featherstone articulated mechanisms.
 */
public final class MjcfSceneBuilder {

  /**
   * Time constant of mechanism equality constraints. MuJoCo raises anything below twice the
   * timestep to that value, so this is the stiffest setting that holds at 500 Hz and faster.
   */
  private static final double EQUALITY_TIME_CONSTANT_SECONDS = 0.004;

  private final String modelName;
  private String integrator = "RK4";
  private @Nullable FieldBoundarySpec fieldBoundary;
  private final List<String> bodyFragments = new ArrayList<>();
  private final List<String> equalityFragments = new ArrayList<>();
  private final List<String> actuatorFragments = new ArrayList<>();

  private MjcfSceneBuilder(final String modelName) {
    this.modelName = modelName;
  }

  /**
   * Starts building a new MJCF scene with the given descriptive model name.
   *
   * @param modelName non-blank MJCF model name
   * @return fluent scene builder
   */
  public static MjcfSceneBuilder named(final String modelName) {
    Objects.requireNonNull(modelName, "modelName");
    if (modelName.isBlank()) {
      throw new IllegalArgumentException("modelName must not be blank");
    }
    return new MjcfSceneBuilder(modelName);
  }

  /**
   * Selects the MuJoCo numerical integrator (for example, {@code "RK4"} or {@code "Euler"}).
   *
   * <p>The default is {@code "RK4"}, which suits energy checks. The {@code YapsWorld} arena runs
   * {@code "Euler"}.
   *
   * @param integratorName MuJoCo integrator name
   * @return this builder
   */
  public MjcfSceneBuilder withIntegrator(final String integratorName) {
    Objects.requireNonNull(integratorName, "integratorName");
    if (integratorName.isBlank()) {
      throw new IllegalArgumentException("integratorName must not be blank");
    }
    this.integrator = integratorName;
    return this;
  }

  /**
   * Adds an analytic FRC playing field floor plane and four perimeter guardrails.
   *
   * @param boundary validated field boundary specification
   * @return this builder
   */
  public MjcfSceneBuilder withFieldBoundary(final FieldBoundarySpec boundary) {
    this.fieldBoundary = Objects.requireNonNull(boundary, "boundary");
    return this;
  }

  /**
   * Adds a dynamic 6-DoF spherical body (such as a foam game piece) to the scene.
   *
   * @param name unique body name
   * @param xMeters initial world X position in meters
   * @param yMeters initial world Y position in meters
   * @param zMeters initial world Z position in meters
   * @param radiusMeters sphere radius in meters
   * @param massKilograms sphere mass in kg
   * @param material contact surface material
   * @return this builder
   */
  public MjcfSceneBuilder withFreeSphere(
      final String name,
      final double xMeters,
      final double yMeters,
      final double zMeters,
      final double radiusMeters,
      final double massKilograms,
      final SurfaceMaterial material) {
    Objects.requireNonNull(name, "name");
    Objects.requireNonNull(material, "material");
    bodyFragments.add(
        String.format(
            Locale.ROOT,
            "    <body name=\"%s\" pos=\"%.6f %.6f %.6f\">\n"
                + "      <freejoint/>\n"
                + "      <geom type=\"sphere\" size=\"%.6f\" mass=\"%.6f\" condim=\"6\""
                + " friction=\"%.6f %.6f %.6f\" solref=\"%.6f %.6f\"/>\n"
                + "    </body>\n",
            name,
            xMeters,
            yMeters,
            zMeters,
            radiusMeters,
            massKilograms,
            material.slidingFriction(),
            material.torsionalFriction(),
            material.rollingFriction(),
            material.contactTimeConstantSeconds(),
            material.contactDampingRatio()));
    return this;
  }

  /**
   * Adds a 2-stage cascading elevator with a MuJoCo joint equality constraint coupling Stage 2 to
   * twice Stage 1's displacement.
   *
   * @param spec validated cascading elevator specification
   * @return this builder
   */
  public MjcfSceneBuilder withCascadingElevator(final CascadingElevatorSpec spec) {
    Objects.requireNonNull(spec, "spec");
    final String j1 = spec.name() + "_stage_one_joint";
    final String j2 = spec.name() + "_carriage_joint";
    final double stageTwoStroke = spec.firstStageStrokeMeters() * 2.0;

    bodyFragments.add(
        String.format(
            Locale.ROOT,
            "    <body name=\"%s_stage_one\" pos=\"%.6f %.6f %.6f\">\n"
                + "      <joint name=\"%s\" type=\"slide\" axis=\"0 0 1\" limited=\"true\""
                + " range=\"0 %.6f\" armature=\"%.6f\" damping=\"%.6f\"/>\n"
                + "      <geom type=\"box\" size=\"0.04 0.04 0.25\" mass=\"%.6f\""
                + " contype=\"0\" conaffinity=\"0\"/>\n"
                + "    </body>\n"
                + "    <body name=\"%s_carriage\" pos=\"%.6f %.6f %.6f\">\n"
                + "      <joint name=\"%s\" type=\"slide\" axis=\"0 0 1\" limited=\"true\""
                + " range=\"0 %.6f\" damping=\"%.6f\"/>\n"
                + "      <geom type=\"box\" size=\"0.08 0.08 0.08\" mass=\"%.6f\""
                + " contype=\"0\" conaffinity=\"0\"/>\n"
                + "    </body>\n",
            spec.name(),
            spec.baseXMeters(),
            spec.baseYMeters(),
            spec.baseZMeters(),
            j1,
            spec.firstStageStrokeMeters(),
            spec.reflectedArmatureKilograms(),
            spec.dampingNewtonsPerMps(),
            spec.firstStageMassKilograms(),
            spec.name(),
            spec.baseXMeters(),
            spec.baseYMeters(),
            spec.baseZMeters(),
            j2,
            stageTwoStroke,
            spec.dampingNewtonsPerMps(),
            spec.carriageMassKilograms()));

    equalityFragments.add(
        String.format(
            Locale.ROOT,
            "    <joint joint1=\"%s\" joint2=\"%s\" polycoef=\"0 2 0 0 0\""
                + " solref=\"%.3f 1.0\"/>\n",
            j2,
            j1,
            EQUALITY_TIME_CONSTANT_SECONDS));

    actuatorFragments.add(
        String.format(
            Locale.ROOT,
            "    <motor name=\"%s_drive\" joint=\"%s\" gear=\"1\"/>\n",
            spec.name(),
            j1));
    return this;
  }

  /**
   * Adds a single-jointed articulated FRC arm modeled as a point mass at the arm tip rotating
   * around the Y-axis in the XZ plane.
   *
   * <p>The hinge gets hard stops when the specification has angle limits, and turns freely
   * otherwise.
   *
   * @param spec validated articulated arm specification
   * @return this builder
   */
  public MjcfSceneBuilder withArticulatedArm(final ArticulatedArmSpec spec) {
    Objects.requireNonNull(spec, "spec");
    final String jointName = spec.name() + "_hinge";
    final String limits =
        spec.hasAngleLimits()
            ? String.format(
                Locale.ROOT,
                " limited=\"true\" range=\"%.6f %.6f\"",
                spec.minAngleRadians(),
                spec.maxAngleRadians())
            : "";
    bodyFragments.add(
        String.format(
            Locale.ROOT,
            "    <body name=\"%s\" pos=\"%.6f %.6f %.6f\">\n"
                + "      <joint name=\"%s\" type=\"hinge\" axis=\"0 1 0\"%s"
                + " armature=\"%.6f\" damping=\"%.6f\"/>\n"
                + "      <inertial pos=\"%.6f 0 0\" mass=\"%.6f\""
                + " diaginertia=\"1e-6 1e-6 1e-6\"/>\n"
                + "      <geom type=\"capsule\" fromto=\"0 0 0 %.6f 0 0\" size=\"0.02\""
                + " contype=\"0\" conaffinity=\"0\"/>\n"
                + "    </body>\n",
            spec.name(),
            spec.pivotXMeters(),
            spec.pivotYMeters(),
            spec.pivotZMeters(),
            jointName,
            limits,
            spec.reflectedArmatureKgMetersSq(),
            spec.dampingNmPerRadPerSec(),
            spec.lengthMeters(),
            spec.massKilograms(),
            spec.lengthMeters()));
    actuatorFragments.add(
        String.format(
            Locale.ROOT,
            "    <motor name=\"%s_motor\" joint=\"%s\" gear=\"1\"/>\n",
            spec.name(),
            jointName));
    return this;
  }

  /**
   * Builds the complete, deterministic MJCF XML document.
   *
   * @return MJCF XML string
   */
  public String build() {
    final StringBuilder xml = new StringBuilder(1024);
    xml.append("<mujoco model=\"").append(modelName).append("\">\n");
    xml.append("  <compiler angle=\"radian\"/>\n");
    xml.append("  <option integrator=\"").append(integrator).append("\"/>\n");
    xml.append("  <worldbody>\n");

    if (fieldBoundary != null) {
      appendFieldBoundary(xml, fieldBoundary);
    }
    for (final String body : bodyFragments) {
      xml.append(body);
    }
    xml.append("  </worldbody>\n");

    if (!equalityFragments.isEmpty()) {
      xml.append("  <equality>\n");
      for (final String eq : equalityFragments) {
        xml.append(eq);
      }
      xml.append("  </equality>\n");
    }

    if (!actuatorFragments.isEmpty()) {
      xml.append("  <actuator>\n");
      for (final String act : actuatorFragments) {
        xml.append(act);
      }
      xml.append("  </actuator>\n");
    }

    xml.append("</mujoco>\n");
    return xml.toString();
  }

  private static void appendFieldBoundary(
      final StringBuilder xml, final FieldBoundarySpec boundary) {
    final double halfLength = boundary.lengthMeters() * 0.5;
    final double halfWidth = boundary.widthMeters() * 0.5;
    final double halfWallHeight = boundary.wallHeightMeters() * 0.5;
    final double halfWallThickness = 0.05;
    final SurfaceMaterial floor = boundary.floorMaterial();
    final SurfaceMaterial wall = boundary.wallMaterial();

    xml.append(
        String.format(
            Locale.ROOT,
            "    <geom name=\"field_carpet\" type=\"plane\" size=\"%.6f %.6f 0.1\" condim=\"6\""
                + " friction=\"%.6f %.6f %.6f\" solref=\"%.6f %.6f\"/>\n",
            halfLength,
            halfWidth,
            floor.slidingFriction(),
            floor.torsionalFriction(),
            floor.rollingFriction(),
            floor.contactTimeConstantSeconds(),
            floor.contactDampingRatio()));

    appendWall(
        xml,
        "wall_north",
        0.0,
        halfWidth + halfWallThickness,
        halfWallHeight,
        halfLength,
        halfWallThickness,
        halfWallHeight,
        wall);
    appendWall(
        xml,
        "wall_south",
        0.0,
        -(halfWidth + halfWallThickness),
        halfWallHeight,
        halfLength,
        halfWallThickness,
        halfWallHeight,
        wall);
    appendWall(
        xml,
        "wall_east",
        halfLength + halfWallThickness,
        0.0,
        halfWallHeight,
        halfWallThickness,
        halfWidth,
        halfWallHeight,
        wall);
    appendWall(
        xml,
        "wall_west",
        -(halfLength + halfWallThickness),
        0.0,
        halfWallHeight,
        halfWallThickness,
        halfWidth,
        halfWallHeight,
        wall);
  }

  private static void appendWall(
      final StringBuilder xml,
      final String name,
      final double posX,
      final double posY,
      final double posZ,
      final double sizeX,
      final double sizeY,
      final double sizeZ,
      final SurfaceMaterial wall) {
    xml.append(
        String.format(
            Locale.ROOT,
            "    <geom name=\"%s\" type=\"box\" pos=\"%.6f %.6f %.6f\""
                + " size=\"%.6f %.6f %.6f\" condim=\"6\" friction=\"%.6f %.6f %.6f\""
                + " solref=\"%.6f %.6f\"/>\n",
            name,
            posX,
            posY,
            posZ,
            sizeX,
            sizeY,
            sizeZ,
            wall.slidingFriction(),
            wall.torsionalFriction(),
            wall.rollingFriction(),
            wall.contactTimeConstantSeconds(),
            wall.contactDampingRatio()));
  }
}
