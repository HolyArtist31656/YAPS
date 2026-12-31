// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

import java.util.Locale;
import java.util.Objects;
import org.wpilib.math.geometry.Translation3d;
import yaps.core.scene.FieldMaterialPreset;
import yaps.spi.SeasonFieldProvider;

/**
 * Writes common field parts as MJCF, for {@link SeasonFieldProvider#mjcfFieldFragment()}.
 *
 * <p>Join the texts of several parts with {@code +}. Everything is in meters, kilograms and
 * degrees, and is measured from the blue origin like the rest of a field pack. Names have to be
 * unique in the whole field.
 *
 * <p>{@link #bar} and {@link #box} without a mass do not move. With a mass, they are the shapes of
 * a part that moves, such as {@link #hinged}.
 */
public final class FieldPartMjcf {

  /** Marks a shape that nobody gave a mass, so that a moving part can refuse it. */
  private static final String NO_MASS = "density=\"0\"";

  /** The text has 5 decimals. A smaller size would become 0. */
  private static final double SMALLEST_SIZE_METERS = 1.0e-4;

  private static final double SMALLEST_MASS_KG = 1.0e-4;
  private static final double SMALLEST_TURN_DEGREES = 1.0e-4;
  private static final double MIN_AXIS_LENGTH = 1.0e-6;

  private FieldPartMjcf() {}

  /**
   * A round bar, pipe, rung, post or peg that does not move.
   *
   * @param name unique name
   * @param start middle of one end
   * @param end middle of the other end. Both ends are rounded, and reach half the diameter farther
   * @param diameterMeters thickness
   * @param material surface, such as {@link FieldMaterialPreset#STEEL} for a bar to hang from
   * @return MJCF of the bar
   */
  public static String bar(
      final String name,
      final Translation3d start,
      final Translation3d end,
      final double diameterMeters,
      final FieldMaterialPreset material) {
    return barGeom(name, start, end, diameterMeters, NO_MASS, material);
  }

  /**
   * A round bar as a shape of a moving part.
   *
   * @param name unique name
   * @param start middle of one end, measured from the pivot of the moving part
   * @param end middle of the other end. Both ends are rounded, and reach half the diameter farther
   * @param diameterMeters thickness
   * @param massKg mass of this shape
   * @param material surface
   * @return MJCF of the bar
   */
  public static String bar(
      final String name,
      final Translation3d start,
      final Translation3d end,
      final double diameterMeters,
      final double massKg,
      final FieldMaterialPreset material) {
    return barGeom(name, start, end, diameterMeters, mass(name, massKg), material);
  }

  /**
   * An upright box that does not move.
   *
   * @param name unique name
   * @param center middle of the box
   * @param lengthXMeters whole length along X
   * @param widthYMeters whole width along Y
   * @param heightZMeters whole height
   * @param material surface
   * @return MJCF of the box
   */
  public static String box(
      final String name,
      final Translation3d center,
      final double lengthXMeters,
      final double widthYMeters,
      final double heightZMeters,
      final FieldMaterialPreset material) {
    return boxGeom(name, center, lengthXMeters, widthYMeters, heightZMeters, NO_MASS, material);
  }

  /**
   * A box as a shape of a moving part.
   *
   * @param name unique name
   * @param center middle of the box, measured from the pivot of the moving part
   * @param lengthXMeters whole length along X
   * @param widthYMeters whole width along Y
   * @param heightZMeters whole height
   * @param massKg mass of this shape
   * @param material surface
   * @return MJCF of the box
   */
  public static String box(
      final String name,
      final Translation3d center,
      final double lengthXMeters,
      final double widthYMeters,
      final double heightZMeters,
      final double massKg,
      final FieldMaterialPreset material) {
    return boxGeom(
        name, center, lengthXMeters, widthYMeters, heightZMeters, mass(name, massKg), material);
  }

  /**
   * A part that turns around a pivot, such as a door, a gate, a flap or a swinging bar.
   *
   * <p>It starts at 0 degrees, the way its shapes are drawn, and its spring pulls it back there.
   * {@link yaps.core.runtime.SimWorld#getFieldParts()} returns where it is, by its name.
   *
   * <p>Leave a gap between the part and the posts beside it, or it can get stuck half open.
   *
   * @param name unique name
   * @param pivot a point on the axis. The shapes are measured from here
   * @param axis direction of the axis, such as (0, 0, 1) for a door
   * @param minDegrees how far it turns backward, 0 or less
   * @param maxDegrees how far it turns forward, 0 or more
   * @param springNmPerRad strength of the spring, or 0 for none
   * @param dampingNmPerRadPerSec how much it slows down, or 0 for not at all
   * @param shapes texts of {@link #bar} and {@link #box} with a mass, or of another moving part
   * @return MJCF of the part
   */
  public static String hinged(
      final String name,
      final Translation3d pivot,
      final Translation3d axis,
      final double minDegrees,
      final double maxDegrees,
      final double springNmPerRad,
      final double dampingNmPerRadPerSec,
      final String... shapes) {
    requireName(name);
    String position = point(name, "pivot", pivot);
    point(name, "axis", axis);
    double length = axis.getNorm();
    if (!Double.isFinite(length) || length < MIN_AXIS_LENGTH) {
      throw problem(name, "axis must not be zero or too long, but is " + axis);
    }
    if (!(Double.isFinite(minDegrees)
        && Double.isFinite(maxDegrees)
        && minDegrees <= 0.0
        && maxDegrees >= 0.0)) {
      throw problem(
          name,
          "minDegrees must be 0 or less, and maxDegrees 0 or more, but they are "
              + minDegrees
              + " and "
              + maxDegrees);
    }
    if (maxDegrees - minDegrees < SMALLEST_TURN_DEGREES) {
      throw problem(
          name,
          "minDegrees must be at least 0.0001 less than maxDegrees, but they are "
              + minDegrees
              + " and "
              + maxDegrees);
    }
    requireNonNegative(name, "springNmPerRad", springNmPerRad);
    requireNonNegative(name, "dampingNmPerRadPerSec", dampingNmPerRadPerSec);
    return format(
        "<body name=\"%s\" pos=\"%s\">"
            + "<joint type=\"hinge\" axis=\"%s\" limited=\"true\" range=\"%.5f %.5f\""
            + " stiffness=\"%.5f\" damping=\"%.5f\"/>\n%s</body>\n",
        name,
        position,
        point(name, "axis", axis.div(length)),
        minDegrees,
        maxDegrees,
        springNmPerRad,
        dampingNmPerRadPerSec,
        movingShapes(name, shapes));
  }

  private static String barGeom(
      final String name,
      final Translation3d start,
      final Translation3d end,
      final double diameterMeters,
      final String mass,
      final FieldMaterialPreset material) {
    requireName(name);
    String ends = point(name, "start", start) + " " + point(name, "end", end);
    requireSize(name, "diameterMeters", diameterMeters);
    requireSize(name, "the distance from start to end", start.getDistance(end));
    return format(
        "<geom name=\"%s\" type=\"capsule\" fromto=\"%s\" size=\"%.5f\" %s %s/>\n",
        name, ends, 0.5 * diameterMeters, mass, contact(material));
  }

  private static String boxGeom(
      final String name,
      final Translation3d center,
      final double lengthXMeters,
      final double widthYMeters,
      final double heightZMeters,
      final String mass,
      final FieldMaterialPreset material) {
    requireName(name);
    String position = point(name, "center", center);
    requireSize(name, "lengthXMeters", lengthXMeters);
    requireSize(name, "widthYMeters", widthYMeters);
    requireSize(name, "heightZMeters", heightZMeters);
    return format(
        "<geom name=\"%s\" type=\"box\" pos=\"%s\" size=\"%.5f %.5f %.5f\" %s %s/>\n",
        name,
        position,
        0.5 * lengthXMeters,
        0.5 * widthYMeters,
        0.5 * heightZMeters,
        mass,
        contact(material));
  }

  private static String movingShapes(final String name, final String... shapes) {
    if (shapes.length == 0) {
      throw problem(name, "a moving part needs at least one shape");
    }
    for (int i = 0; i < shapes.length; i++) {
      if (Objects.requireNonNull(shapes[i], "shape").isBlank()) {
        throw problem(name, "shape " + (i + 1) + " is blank");
      }
      if (shapes[i].contains(NO_MASS)) {
        throw problem(
            name, "shape " + (i + 1) + " has no mass. Use the bar(...) or box(...) with massKg");
      }
    }
    return String.join("", shapes);
  }

  private static String contact(final FieldMaterialPreset material) {
    return Objects.requireNonNull(material, "material").contactAttributes();
  }

  private static String mass(final String name, final double massKg) {
    if (!Double.isFinite(massKg) || massKg < SMALLEST_MASS_KG) {
      throw problem(name, "massKg must be finite and at least 0.0001, but is " + massKg);
    }
    return format("mass=\"%.5f\"", massKg);
  }

  private static String point(final String name, final String field, final Translation3d value) {
    Objects.requireNonNull(value, field);
    if (!Double.isFinite(value.getX())
        || !Double.isFinite(value.getY())
        || !Double.isFinite(value.getZ())) {
      throw problem(name, field + " must be finite, but is " + value);
    }
    return format("%.5f %.5f %.5f", value.getX(), value.getY(), value.getZ());
  }

  private static void requireName(final String name) {
    if (Objects.requireNonNull(name, "name").isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    if (name.chars().anyMatch(letter -> letter < ' ' || "\"<>&".indexOf(letter) >= 0)) {
      throw problem(name, "a name must not contain \", <, >, & or a line break or tab");
    }
  }

  private static void requireSize(final String name, final String field, final double value) {
    if (!Double.isFinite(value) || value < SMALLEST_SIZE_METERS) {
      throw problem(name, field + " must be finite and at least 0.0001 m, but is " + value);
    }
  }

  private static void requireNonNegative(
      final String name, final String field, final double value) {
    if (!Double.isFinite(value) || value < 0.0) {
      throw problem(name, field + " must be finite and 0 or more, but is " + value);
    }
  }

  private static IllegalArgumentException problem(final String name, final String message) {
    return new IllegalArgumentException("field part '" + name + "': " + message);
  }

  @SuppressWarnings("AnnotateFormatMethod") // @FormatMethod would add a dependency.
  private static String format(final String text, final Object... values) {
    return String.format(Locale.ROOT, text, values);
  }
}
