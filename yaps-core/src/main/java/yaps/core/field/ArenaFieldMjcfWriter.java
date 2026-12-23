// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

import java.util.List;
import java.util.Locale;
import yaps.core.scene.FieldMaterialPreset;

/**
 * Writes an {@link ArenaFieldConfig} as MJCF.
 *
 * <p>The order of the bodies matters. {@code YapsWorld} finds the four walls first, and another
 * order changes the last bits of every simulated trajectory.
 */
final class ArenaFieldMjcfWriter {

  private static final int FUNNEL_PANELS = 6;

  /** Leaves room for the soft stop, so that hard hits stay below the configured deflection. */
  private static final double WALL_STOP_FRACTION = 0.75;

  private static final double RAMP_SLAB_HALF_THICKNESS_METERS = 0.020;
  private static final double DECK_OVERHANG_METERS = 0.02;
  private static final double DECK_CENTER_ABOVE_BASE_METERS = 0.04;

  private final ArenaFieldConfig field;
  private final StringBuilder xml = new StringBuilder(8192);

  ArenaFieldMjcfWriter(final ArenaFieldConfig field) {
    this.field = field;
  }

  String write() {
    ArenaFieldConfig.PerimeterConfig perimeter = field.perimeter();
    if (perimeter != null) {
      appendPerimeter(perimeter);
    }
    field.ramps().forEach(this::appendRamp);
    // Each net follows the funnel at the same place in its list.
    List<ArenaFieldConfig.ScoringFunnel> funnels = field.funnels();
    List<ArenaFieldConfig.BackstopNet> nets = field.backstopNets();
    for (int i = 0; i < Math.max(funnels.size(), nets.size()); i++) {
      if (i < funnels.size()) {
        appendFunnel(funnels.get(i));
      }
      if (i < nets.size()) {
        appendNet(nets.get(i));
      }
    }
    return xml.toString();
  }

  @SuppressWarnings("AnnotateFormatMethod") // @FormatMethod would add a dependency.
  private void append(final String format, final Object... values) {
    xml.append(String.format(Locale.ROOT, format, values));
  }

  private void appendPerimeter(final ArenaFieldConfig.PerimeterConfig perimeter) {
    double length = field.fieldLengthMeters();
    double width = field.fieldWidthMeters();
    double halfLength = 0.5 * length;
    double halfWidth = 0.5 * width;
    double allianceHalfHeight = 0.5 * perimeter.allianceWallHeightMeters();
    double sideHalfHeight = 0.5 * perimeter.sideWallHeightMeters();
    appendWall(perimeter, "blue", -0.05, halfWidth, 0.05, halfWidth, allianceHalfHeight);
    appendWall(perimeter, "red", length + 0.05, halfWidth, 0.05, halfWidth, allianceHalfHeight);
    appendWall(perimeter, "south", halfLength, -0.05, halfLength, 0.05, sideHalfHeight);
    appendWall(perimeter, "north", halfLength, width + 0.05, halfLength, 0.05, sideHalfHeight);
  }

  private void appendWall(
      final ArenaFieldConfig.PerimeterConfig perimeter,
      final String side,
      final double centerX,
      final double centerY,
      final double halfX,
      final double halfY,
      final double halfHeight) {
    boolean allianceWall = side.equals("blue") || side.equals("red");
    boolean outwardIsNegative = side.equals("blue") || side.equals("south");
    double stop = WALL_STOP_FRACTION * perimeter.maxDeflectionMeters();
    append(
        "<body name=\"wall_%s_flex\" pos=\"%.3f %.3f %.3f\"><joint type=\"slide\" axis=\"%s\""
            + " stiffness=\"%.1f\" damping=\"%.1f\" limited=\"true\" range=\"%.4f %.4f\""
            + " solreflimit=\"0.005 1.0\" solimplimit=\"0.97 0.995 0.001\"/>"
            + "<geom type=\"box\" size=\"%.3f %.3f %.3f\" mass=\"25\""
            + " contype=\"2\" conaffinity=\"1\" %s/>"
            + "</body>",
        side,
        centerX,
        centerY,
        halfHeight + 0.005,
        allianceWall ? "1 0 0" : "0 1 0",
        perimeter.stiffnessNewtonsPerMeter(),
        perimeter.dampingNewtonSecondsPerMeter(),
        outwardIsNegative ? -stop : 0.0,
        outwardIsNegative ? 0.0 : stop,
        halfX,
        halfY,
        halfHeight,
        perimeter.material().contactAttributes());
  }

  private void appendRamp(final ArenaFieldConfig.FieldRamp ramp) {
    double halfRun = 0.5 * ramp.lengthXMeters();
    double slopeRadians = Math.atan2(ramp.crestHeightMeters(), halfRun);
    double slopeDegrees = Math.toDegrees(slopeRadians);
    double halfSlope = 0.5 * Math.hypot(halfRun, ramp.crestHeightMeters());
    // Shift each slab along its normal, so that its upper face lies on the slope.
    double shiftX = RAMP_SLAB_HALF_THICKNESS_METERS * Math.sin(slopeRadians);
    double centerZ =
        0.5 * ramp.crestHeightMeters() - RAMP_SLAB_HALF_THICKNESS_METERS * Math.cos(slopeRadians);
    appendRampSlab(
        ramp,
        "a",
        ramp.centerXMeters() - 0.5 * halfRun + shiftX,
        centerZ,
        -slopeDegrees,
        halfSlope);
    appendRampSlab(
        ramp, "b", ramp.centerXMeters() + 0.5 * halfRun - shiftX, centerZ, slopeDegrees, halfSlope);
  }

  private void appendRampSlab(
      final ArenaFieldConfig.FieldRamp ramp,
      final String suffix,
      final double centerX,
      final double centerZ,
      final double tiltDegrees,
      final double halfSlope) {
    append(
        "<geom name=\"%s_%s\" type=\"box\" pos=\"%.4f %.3f %.4f\" euler=\"0 %.4f 0\""
            + " size=\"%.4f %.3f %.3f\" %s/>",
        ramp.name(),
        suffix,
        centerX,
        ramp.centerYMeters(),
        centerZ,
        tiltDegrees,
        halfSlope,
        0.5 * ramp.widthYMeters(),
        RAMP_SLAB_HALF_THICKNESS_METERS,
        ramp.material().contactAttributes());
  }

  private void appendFunnel(final ArenaFieldConfig.ScoringFunnel funnel) {
    ArenaFieldConfig.FunnelBase base = funnel.base();
    if (base != null) {
      appendFunnelBase(funnel, base);
    }
    double middleRadius = 0.5 * (funnel.topRadiusMeters() + funnel.throatRadiusMeters());
    double middleHeight = 0.5 * (funnel.rimHeightMeters() + funnel.throatHeightMeters());
    double radiusChange = funnel.topRadiusMeters() - funnel.throatRadiusMeters();
    double heightChange = funnel.rimHeightMeters() - funnel.throatHeightMeters();
    double halfTilt = 0.5 * Math.atan2(radiusChange, heightChange);
    double halfSlant = 0.5 * Math.hypot(radiusChange, heightChange);
    double halfFace = middleRadius / Math.sqrt(3.0);
    for (int panel = 0; panel < FUNNEL_PANELS; panel++) {
      double angle = Math.toRadians(30.0 + 60.0 * panel);
      double cos = Math.cos(angle);
      double sin = Math.sin(angle);
      double halfAngle = 0.5 * angle;
      append(
          "<body name=\"%s_p%d\" pos=\"%.3f %.3f %.3f\"><joint type=\"hinge\""
              + " axis=\"%.4f %.4f 0\" stiffness=\"%.1f\" damping=\"%.1f\""
              + " limited=\"true\" range=\"-10.0 10.0\"/>"
              + "<geom type=\"box\" quat=\"%.5f %.5f %.5f %.5f\" size=\"0.012 %.3f %.3f\""
              + " mass=\"1.4\" contype=\"2\" conaffinity=\"1\" %s/></body>",
          funnel.name(),
          panel,
          funnel.centerXMeters() + middleRadius * cos,
          funnel.centerYMeters() + middleRadius * sin,
          middleHeight,
          -sin,
          cos,
          funnel.stiffnessNewtonMetersPerRadian(),
          funnel.dampingNewtonMeterSecondsPerRadian(),
          Math.cos(halfAngle) * Math.cos(halfTilt),
          -Math.sin(halfAngle) * Math.sin(halfTilt),
          Math.cos(halfAngle) * Math.sin(halfTilt),
          Math.sin(halfAngle) * Math.cos(halfTilt),
          halfFace,
          halfSlant,
          funnel.material().contactAttributes());
    }
  }

  private void appendFunnelBase(
      final ArenaFieldConfig.ScoringFunnel funnel, final ArenaFieldConfig.FunnelBase base) {
    double halfWidth = 0.5 * base.widthMeters();
    double halfHeight = 0.5 * base.heightMeters();
    String aluminum = FieldMaterialPreset.ALUMINUM.contactAttributes();
    append(
        "<geom name=\"%s_base\" type=\"box\" pos=\"%.3f %.3f %.3f\" size=\"%.3f %.3f %.3f\" %s/>",
        funnel.name(),
        funnel.centerXMeters(),
        funnel.centerYMeters(),
        halfHeight,
        halfWidth,
        halfWidth,
        halfHeight,
        aluminum);
    append(
        "<geom name=\"%s_top_slope\" type=\"box\" pos=\"%.3f %.3f %.3f\""
            + " euler=\"0 %.2f 0\" size=\"%.3f %.3f 0.030\" %s/>",
        funnel.name(),
        funnel.centerXMeters(),
        funnel.centerYMeters(),
        base.heightMeters() + DECK_CENTER_ABOVE_BASE_METERS,
        base.deckTiltDegrees(),
        halfWidth + DECK_OVERHANG_METERS,
        halfWidth + DECK_OVERHANG_METERS,
        aluminum);
  }

  private void appendNet(final ArenaFieldConfig.BackstopNet net) {
    append(
        "<body name=\"%s\" pos=\"%.3f %.3f %.3f\"><joint type=\"hinge\" axis=\"0 1 0\""
            + " stiffness=\"%.1f\" damping=\"%.1f\" limited=\"true\" range=\"-22.0 22.0\"/>"
            + "<geom type=\"box\" size=\"0.012 %.3f %.3f\" mass=\"0.8\""
            + " contype=\"2\" conaffinity=\"1\" %s/></body>",
        net.name(),
        net.centerXMeters(),
        net.centerYMeters(),
        net.centerZMeters(),
        net.stiffnessNewtonMetersPerRadian(),
        net.dampingNewtonMeterSecondsPerRadian(),
        0.5 * net.widthYMeters(),
        0.5 * net.heightMeters(),
        net.material().contactAttributes());
  }
}
