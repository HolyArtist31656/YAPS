// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.List;
import java.util.Locale;

/**
 * Physical field geometry and material compliance spec (compliant perimeter walls, driveable Bump
 * ramps, and 6-panel hexagonal flexing polycarbonate Hub funnels) matching YACS {@code
 * yaps-field.json}.
 *
 * @param perimeter compliant perimeter wall spec
 * @param ramps driveable 3D double-ramp Bump specs
 * @param funnels flexing polycarbonate Hub funnel specs
 */
public record ArenaFieldSpec(
    PerimeterSpec perimeter, List<BumpRamp> ramps, List<HubFunnel> funnels) {

  /**
   * Compliant perimeter wall specification.
   *
   * @param allianceWallHeightM alliance glass height
   * @param sideWallHeightM side guardrail height
   * @param stiffnessNPerM spring stiffness
   * @param dampingNsPerM viscous damping
   * @param maxFlexM max elastic deflection
   * @param material material preset
   */
  public record PerimeterSpec(
      double allianceWallHeightM,
      double sideWallHeightM,
      double stiffnessNPerM,
      double dampingNsPerM,
      double maxFlexM,
      FieldMaterialPreset material) {}

  /**
   * Driveable 3D double-ramp Bump specification.
   *
   * @param name ramp name
   * @param xCenter center X
   * @param yCenter center Y
   * @param lengthX total X run
   * @param widthY total Y width
   * @param crestHeightM crest height
   * @param material material preset
   */
  public record BumpRamp(
      String name,
      double xCenter,
      double yCenter,
      double lengthX,
      double widthY,
      double crestHeightM,
      FieldMaterialPreset material) {}

  /**
   * Flexing hexagonal polycarbonate Hub funnel specification.
   *
   * @param name funnel name
   * @param alliance BLUE or RED
   * @param xCenter center X
   * @param yCenter center Y
   * @param rimHeightM top rim Z
   * @param throatHeightM bottom throat Z
   * @param topRadiusM top opening apothem radius
   * @param throatRadiusM bottom throat apothem radius
   * @param stiffnessNmPerRad hinge stiffness
   * @param dampingNmsPerRad hinge damping
   * @param material material preset
   */
  public record HubFunnel(
      String name,
      String alliance,
      double xCenter,
      double yCenter,
      double rimHeightM,
      double throatHeightM,
      double topRadiusM,
      double throatRadiusM,
      double stiffnessNmPerRad,
      double dampingNmsPerRad,
      FieldMaterialPreset material) {}

  /**
   * Returns the official 2026 REBUILT compliant field spec (8.07 m carpet width).
   *
   * @param fieldL field length in meters
   * @param fieldW field width in meters
   * @return 2026 REBUILT spec
   */
  public static ArenaFieldSpec rebuilt2026Default(final double fieldL, final double fieldW) {
    double w = Math.min(fieldW, 8.07);
    var perim =
        new PerimeterSpec(2.13, 0.51, 45000.0, 2400.0, 0.035, FieldMaterialPreset.POLYCARBONATE);
    var ramps =
        List.of(
            new BumpRamp(
                "blue_south_bump", 4.62, 2.38, 1.12, 1.85, 0.165, FieldMaterialPreset.PLYWOOD_BUMP),
            new BumpRamp(
                "blue_north_bump", 4.62, 5.69, 1.12, 1.85, 0.165, FieldMaterialPreset.PLYWOOD_BUMP),
            new BumpRamp(
                "red_south_bump",
                fieldL - 4.62,
                2.38,
                1.12,
                1.85,
                0.165,
                FieldMaterialPreset.PLYWOOD_BUMP),
            new BumpRamp(
                "red_north_bump",
                fieldL - 4.62,
                5.69,
                1.12,
                1.85,
                0.165,
                FieldMaterialPreset.PLYWOOD_BUMP));
    var funnels =
        List.of(
            new HubFunnel(
                "blue_hub_funnel",
                "BLUE",
                4.62,
                0.5 * w,
                1.83,
                1.25,
                0.54,
                0.28,
                35.0,
                1.8,
                FieldMaterialPreset.POLYCARBONATE),
            new HubFunnel(
                "red_hub_funnel",
                "RED",
                fieldL - 4.62,
                0.5 * w,
                1.83,
                1.25,
                0.54,
                0.28,
                35.0,
                1.8,
                FieldMaterialPreset.POLYCARBONATE));
    return new ArenaFieldSpec(perim, ramps, funnels);
  }

  /**
   * Appends compliant perimeter walls, 3D Bump ramps, and 6-panel hexagonal Hub funnels to MJCF.
   *
   * @param sb target StringBuilder (placed after robot and game-piece bodies)
   * @param spec arena field specification
   * @param fieldL field length in meters
   * @param fieldW field width in meters
   */
  public static void appendMjcfElements(
      final StringBuilder sb, final ArenaFieldSpec spec, final double fieldL, final double fieldW) {
    if (spec == null) {
      return;
    }
    double w = Math.min(fieldW, 8.07);
    var p = spec.perimeter();
    if (p != null) {
      double hA = 0.5 * p.allianceWallHeightM(), hS = 0.5 * p.sideWallHeightM();
      double halfL = 0.5 * fieldL, halfW = 0.5 * w;
      double lim = 0.75 * p.maxFlexM();
      var m = p.material();
      String jFmt =
          "<body name=\"%s\" pos=\"%.3f %.3f %.3f\"><joint type=\"slide\" axis=\"%s\""
              + " stiffness=\"%.1f\" damping=\"%.1f\" limited=\"true\" range=\"%.4f %.4f\""
              + " solreflimit=\"0.005 1.0\" solimplimit=\"0.97 0.995 0.001\"/>"
              + "<geom type=\"box\" size=\"%.3f %.3f %.3f\" mass=\"25\""
              + " contype=\"2\" conaffinity=\"1\" friction=\"%s\" solref=\"%s\" solimp=\"%s\"/>"
              + "</body>";
      sb.append(
          String.format(
              Locale.ROOT,
              jFmt,
              "wall_blue_flex",
              -0.05,
              halfW,
              hA + 0.005,
              "1 0 0",
              p.stiffnessNPerM(),
              p.dampingNsPerM(),
              -lim,
              0.0,
              0.05,
              halfW,
              hA,
              m.friction(),
              m.solref(),
              m.solimp()));
      sb.append(
          String.format(
              Locale.ROOT,
              jFmt,
              "wall_red_flex",
              fieldL + 0.05,
              halfW,
              hA + 0.005,
              "1 0 0",
              p.stiffnessNPerM(),
              p.dampingNsPerM(),
              0.0,
              lim,
              0.05,
              halfW,
              hA,
              m.friction(),
              m.solref(),
              m.solimp()));
      sb.append(
          String.format(
              Locale.ROOT,
              jFmt,
              "wall_south_flex",
              halfL,
              -0.05,
              hS + 0.005,
              "0 1 0",
              p.stiffnessNPerM(),
              p.dampingNsPerM(),
              -lim,
              0.0,
              halfL,
              0.05,
              hS,
              m.friction(),
              m.solref(),
              m.solimp()));
      sb.append(
          String.format(
              Locale.ROOT,
              jFmt,
              "wall_north_flex",
              halfL,
              w + 0.05,
              hS + 0.005,
              "0 1 0",
              p.stiffnessNPerM(),
              p.dampingNsPerM(),
              0.0,
              lim,
              halfL,
              0.05,
              hS,
              m.friction(),
              m.solref(),
              m.solimp()));
    }
    for (BumpRamp r : spec.ramps()) {
      double hr = 0.5 * r.lengthX();
      double thRad = Math.atan2(r.crestHeightM(), hr);
      double th = Math.toDegrees(thRad);
      double halfSlope = 0.5 * Math.hypot(hr, r.crestHeightM()), halfW = 0.5 * r.widthY();
      double slabT = 0.020;
      double dxN = slabT * Math.sin(thRad);
      double zc = 0.5 * r.crestHeightM() - slabT * Math.cos(thRad);
      var m = r.material();
      sb.append(
          String.format(
              Locale.ROOT,
              "<geom name=\"%s_a\" type=\"box\" pos=\"%.4f %.3f %.4f\" euler=\"0 %.4f 0\""
                  + " size=\"%.4f %.3f 0.020\" friction=\"%s\" solref=\"%s\" solimp=\"%s\"/>",
              r.name(),
              r.xCenter() - 0.5 * hr + dxN,
              r.yCenter(),
              zc,
              -th,
              halfSlope,
              halfW,
              m.friction(),
              m.solref(),
              m.solimp()));
      sb.append(
          String.format(
              Locale.ROOT,
              "<geom name=\"%s_b\" type=\"box\" pos=\"%.4f %.3f %.4f\" euler=\"0 %.4f 0\""
                  + " size=\"%.4f %.3f 0.020\" friction=\"%s\" solref=\"%s\" solimp=\"%s\"/>",
              r.name(),
              r.xCenter() + 0.5 * hr - dxN,
              r.yCenter(),
              zc,
              th,
              halfSlope,
              halfW,
              m.friction(),
              m.solref(),
              m.solimp()));
    }
    for (HubFunnel f : spec.funnels()) {
      var al = FieldMaterialPreset.ALUMINUM;
      boolean isBlue = f.alliance().equalsIgnoreCase("BLUE");
      sb.append(
          String.format(
              Locale.ROOT,
              "<geom name=\"%s_base\" type=\"box\" pos=\"%.3f %.3f 0.540\" size=\"0.58 0.58 0.540\""
                  + " friction=\"%s\" solref=\"%s\" solimp=\"%s\"/>",
              f.name(),
              f.xCenter(),
              f.yCenter(),
              al.friction(),
              al.solref(),
              al.solimp()));
      sb.append(
          String.format(
              Locale.ROOT,
              "<geom name=\"%s_top_slope\" type=\"box\" pos=\"%.3f %.3f 1.120\""
                  + " euler=\"0 %.2f 0\" size=\"0.60 0.60 0.030\" friction=\"%s\" solref=\"%s\""
                  + " solimp=\"%s\"/>",
              f.name(),
              f.xCenter(),
              f.yCenter(),
              isBlue ? 12.0 : -12.0,
              al.friction(),
              al.solref(),
              al.solimp()));
      double midR = 0.5 * (f.topRadiusM() + f.throatRadiusM());
      double midZ = 0.5 * (f.rimHeightM() + f.throatHeightM());
      double dr = f.topRadiusM() - f.throatRadiusM(), dz = f.rimHeightM() - f.throatHeightM();
      double phiRad = Math.atan2(dr, dz), halfSlant = 0.5 * Math.hypot(dr, dz);
      double halfFace = midR / Math.sqrt(3.0);
      var m = f.material();
      for (int k = 0; k < 6; k++) {
        double alpha = Math.toRadians(30.0 + 60.0 * k);
        double ca = Math.cos(alpha), sa = Math.sin(alpha);
        double halfA = 0.5 * alpha, halfP = 0.5 * phiRad;
        double qw = Math.cos(halfA) * Math.cos(halfP);
        double qx = -Math.sin(halfA) * Math.sin(halfP);
        double qy = Math.cos(halfA) * Math.sin(halfP);
        double qz = Math.sin(halfA) * Math.cos(halfP);
        sb.append(
            String.format(
                Locale.ROOT,
                "<body name=\"%s_p%d\" pos=\"%.3f %.3f %.3f\"><joint type=\"hinge\""
                    + " axis=\"%.4f %.4f 0\" stiffness=\"%.1f\" damping=\"%.1f\""
                    + " limited=\"true\" range=\"-10.0 10.0\"/>"
                    + "<geom type=\"box\" quat=\"%.5f %.5f %.5f %.5f\" size=\"0.012 %.3f %.3f\""
                    + " mass=\"1.4\" contype=\"2\" conaffinity=\"1\" friction=\"%s\""
                    + " solref=\"%s\" solimp=\"%s\"/></body>",
                f.name(),
                k,
                f.xCenter() + midR * ca,
                f.yCenter() + midR * sa,
                midZ,
                -sa,
                ca,
                f.stiffnessNmPerRad(),
                f.dampingNmsPerRad(),
                qw,
                qx,
                qy,
                qz,
                halfFace,
                halfSlant,
                m.friction(),
                m.solref(),
                m.solimp()));
      }
      var nt = FieldMaterialPreset.NETTING;
      double nx =
          isBlue ? f.xCenter() + f.topRadiusM() + 0.06 : f.xCenter() - f.topRadiusM() - 0.06;
      sb.append(
          String.format(
              Locale.ROOT,
              "<body name=\"%s_net\" pos=\"%.3f %.3f %.3f\"><joint type=\"hinge\" axis=\"0 1 0\""
                  + " stiffness=\"12.0\" damping=\"1.2\" limited=\"true\" range=\"-22.0 22.0\"/>"
                  + "<geom type=\"box\" size=\"0.012 0.620 0.520\" mass=\"0.8\""
                  + " contype=\"2\" conaffinity=\"1\" friction=\"%s\" solref=\"%s\""
                  + " solimp=\"%s\"/></body>",
              f.name(),
              nx,
              f.yCenter(),
              f.rimHeightM() + 0.52,
              nt.friction(),
              nt.solref(),
              nt.solimp()));
    }
  }
}
