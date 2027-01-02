// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import java.util.Objects;

/**
 * Closes the loop of a four-bar linkage in MJCF and checks that it can hold together.
 *
 * <p>MJCF bodies form a tree, so one pin of a closed loop must be a constraint. Here the base
 * carries the crank and the rocker, the crank carries the coupler, and an equality {@code
 * <connect>} pins the end of the coupler to the end of the rocker.
 *
 * <p>The linkage moves in the XZ plane of the base. Angles are measured from +X toward +Z, for
 * every link against the base and not against the link before it. All joints are 0 in the home
 * pose.
 *
 * <p>Call {@link #validate} first, then put {@link #bodiesMjcf} into the base body, {@link
 * #equalityMjcf()} into {@code <equality>} and {@link #contactExcludesMjcf()} into {@code
 * <contact>}.
 *
 * @param name prefix of all MJCF names, from letters, digits, {@code _} and {@code -}
 * @param geometry pivots and link lengths
 * @param home link angles in which the model is written
 * @param solrefTimeConstantSeconds first value of {@code solref} in seconds
 * @param solrefDampingRatio second value of {@code solref}, 1 for critical damping
 */
public record FourBarLoopClosure(
    String name,
    Geometry geometry,
    Pose home,
    double solrefTimeConstantSeconds,
    double solrefDampingRatio) {

  /** Largest gap between the two halves of the closing pin in the home pose, in meters. */
  public static final double MAX_HOME_ANCHOR_ERROR_METERS = 1e-6;

  /** The time constant must be at least this many time steps. */
  public static final double MIN_TIME_CONSTANT_STEPS = 2.0;

  /** Close to 1, so that loads on the links barely pull the pin apart. */
  private static final String SOLIMP = "0.99 0.999 0.001 0.5 2";

  /**
   * Pivots and link lengths. The crank turns about the origin of the base.
   *
   * @param rockerPivotXMeters X position of the rocker pivot in meters
   * @param rockerPivotZMeters Z position of the rocker pivot in meters
   * @param crankMeters length of the crank in meters
   * @param couplerMeters length of the coupler in meters
   * @param rockerMeters length of the rocker in meters
   */
  public record Geometry(
      double rockerPivotXMeters,
      double rockerPivotZMeters,
      double crankMeters,
      double couplerMeters,
      double rockerMeters) {

    /** Checks that all values are finite and the lengths positive. */
    public Geometry {
      if (!Double.isFinite(rockerPivotXMeters) || !Double.isFinite(rockerPivotZMeters)) {
        throw new IllegalArgumentException("The rocker pivot must be finite");
      }
      requirePositive(crankMeters, "crankMeters");
      requirePositive(couplerMeters, "couplerMeters");
      requirePositive(rockerMeters, "rockerMeters");
    }
  }

  /**
   * Link angles against the base.
   *
   * @param crankRadians angle of the crank in radians
   * @param couplerRadians angle from the crank pin to the closing pin in radians
   * @param rockerRadians angle from the rocker pivot to the closing pin in radians
   */
  public record Pose(double crankRadians, double couplerRadians, double rockerRadians) {

    /** Checks that the angles are finite. */
    public Pose {
      if (!Double.isFinite(crankRadians)
          || !Double.isFinite(couplerRadians)
          || !Double.isFinite(rockerRadians)) {
        throw new IllegalArgumentException("The link angles must be finite");
      }
    }
  }

  /** Side of the closing pin, looking from the crank pin to the rocker pivot with +Z up. */
  public enum PinSide {
    /** Left of the line. */
    LEFT,
    /** Right of the line. */
    RIGHT
  }

  /** Checks the name and the {@code solref} values. */
  public FourBarLoopClosure {
    Objects.requireNonNull(name, "name");
    Objects.requireNonNull(geometry, "geometry");
    Objects.requireNonNull(home, "home");
    if (!name.matches("[A-Za-z0-9_-]+")) {
      throw new IllegalArgumentException("name may only have letters, digits, _ and -: " + name);
    }
    requirePositive(solrefTimeConstantSeconds, "solrefTimeConstantSeconds");
    requirePositive(solrefDampingRatio, "solrefDampingRatio");
  }

  /**
   * Finds the link angles for a crank angle.
   *
   * @param geometry pivots and link lengths
   * @param crankRadians angle of the crank in radians
   * @param side which of the two possible assemblies to use
   * @return angles at which the closing pin fits
   * @throws IllegalArgumentException if the links do not reach each other at this crank angle
   */
  public static Pose solve(final Geometry geometry, final double crankRadians, final PinSide side) {
    final double crankPinX = geometry.crankMeters() * StrictMath.cos(crankRadians);
    final double crankPinZ = geometry.crankMeters() * StrictMath.sin(crankRadians);
    final double toPivotX = geometry.rockerPivotXMeters() - crankPinX;
    final double toPivotZ = geometry.rockerPivotZMeters() - crankPinZ;
    final double distance = StrictMath.hypot(toPivotX, toPivotZ);
    final double coupler = geometry.couplerMeters();
    final double rocker = geometry.rockerMeters();
    // Also false for NaN, which comes from a crank angle that is not finite.
    if (!(distance > StrictMath.abs(coupler - rocker) && distance < coupler + rocker)) {
      throw new IllegalArgumentException(
          "The coupler and the rocker do not meet at a crank angle of " + crankRadians + " rad");
    }
    final double cosine =
        (coupler * coupler + distance * distance - rocker * rocker) / (2.0 * coupler * distance);
    final double corner = StrictMath.acos(Math.clamp(cosine, -1.0, 1.0));
    final double couplerRadians =
        StrictMath.atan2(toPivotZ, toPivotX) + (side == PinSide.LEFT ? corner : -corner);
    final double rockerRadians =
        StrictMath.atan2(
            coupler * StrictMath.sin(couplerRadians) - toPivotZ,
            coupler * StrictMath.cos(couplerRadians) - toPivotX);
    return new Pose(crankRadians, couplerRadians, rockerRadians);
  }

  /**
   * Returns the gap between the end of the coupler and the end of the rocker.
   *
   * @param pose link angles, for example read back from a simulation
   * @return distance in meters, 0 if the loop is closed
   */
  public double anchorErrorMeters(final Pose pose) {
    final double couplerEndX =
        geometry.crankMeters() * StrictMath.cos(pose.crankRadians())
            + geometry.couplerMeters() * StrictMath.cos(pose.couplerRadians());
    final double couplerEndZ =
        geometry.crankMeters() * StrictMath.sin(pose.crankRadians())
            + geometry.couplerMeters() * StrictMath.sin(pose.couplerRadians());
    final double rockerEndX =
        geometry.rockerPivotXMeters()
            + geometry.rockerMeters() * StrictMath.cos(pose.rockerRadians());
    final double rockerEndZ =
        geometry.rockerPivotZMeters()
            + geometry.rockerMeters() * StrictMath.sin(pose.rockerRadians());
    return StrictMath.hypot(couplerEndX - rockerEndX, couplerEndZ - rockerEndZ);
  }

  /**
   * Checks the loop against the time step of the simulation.
   *
   * <p>MuJoCo reports neither problem. It raises a {@code solref} time constant that is too short,
   * and it takes the anchor on the rocker from the home pose, so a gap there stays in the linkage.
   *
   * @param timestepSeconds time step of MuJoCo in seconds
   * @throws IllegalArgumentException if the time constant is shorter than 2 time steps, or the pin
   *     has a gap of more than 1e-6 m in the home pose
   */
  public void validate(final double timestepSeconds) {
    requirePositive(timestepSeconds, "timestepSeconds");
    if (solrefTimeConstantSeconds < MIN_TIME_CONSTANT_STEPS * timestepSeconds) {
      throw new IllegalArgumentException(
          name
              + ": solref time constant "
              + solrefTimeConstantSeconds
              + " s is shorter than 2 time steps of "
              + timestepSeconds
              + " s");
    }
    final double error = anchorErrorMeters(home);
    if (error > MAX_HOME_ANCHOR_ERROR_METERS) {
      throw new IllegalArgumentException(
          name + ": the closing pin has a gap of " + error + " m in the home pose");
    }
  }

  /**
   * Returns the name of the crank body. Its joint is {@code <name>_crank_joint}.
   *
   * @return MJCF body name
   */
  public String crankBodyName() {
    return name + "_crank";
  }

  /**
   * Returns the name of the coupler body. Its joint is {@code <name>_coupler_joint}.
   *
   * @return MJCF body name
   */
  public String couplerBodyName() {
    return name + "_coupler";
  }

  /**
   * Returns the name of the rocker body. Its joint is {@code <name>_rocker_joint}.
   *
   * @return MJCF body name
   */
  public String rockerBodyName() {
    return name + "_rocker";
  }

  /**
   * Returns the three links as capsules in the home pose.
   *
   * @param linkRadiusMeters radius of each link in meters
   * @param linkMassKg mass of each link in kg
   * @return children of the base body
   */
  public String bodiesMjcf(final double linkRadiusMeters, final double linkMassKg) {
    requirePositive(linkRadiusMeters, "linkRadiusMeters");
    requirePositive(linkMassKg, "linkMassKg");
    final String geomEnd = " 0 0\" size=\"" + linkRadiusMeters + "\" mass=\"" + linkMassKg + "\"/>";
    return openBody(crankBodyName(), 0.0, 0.0, home.crankRadians())
        + "<geom type=\"capsule\" fromto=\"0 0 0 "
        + geometry.crankMeters()
        + geomEnd
        + openBody(
            couplerBodyName(),
            geometry.crankMeters(),
            0.0,
            home.couplerRadians() - home.crankRadians())
        + "<geom type=\"capsule\" fromto=\"0 0 0 "
        + geometry.couplerMeters()
        + geomEnd
        + "</body></body>"
        + openBody(
            rockerBodyName(),
            geometry.rockerPivotXMeters(),
            geometry.rockerPivotZMeters(),
            home.rockerRadians())
        + "<geom type=\"capsule\" fromto=\"0 0 0 "
        + geometry.rockerMeters()
        + geomEnd
        + "</body>";
  }

  /**
   * Returns the constraint that closes the loop.
   *
   * @return child of an {@code <equality>} element
   */
  public String equalityMjcf() {
    return "<connect name=\""
        + name
        + "_loop\" body1=\""
        + couplerBodyName()
        + "\" body2=\""
        + rockerBodyName()
        + "\" anchor=\""
        + geometry.couplerMeters()
        + " 0 0\" solref=\""
        + solrefTimeConstantSeconds
        + " "
        + solrefDampingRatio
        + "\" solimp=\""
        + SOLIMP
        + "\"/>";
  }

  /**
   * Returns the contact exclusions between the links.
   *
   * <p>MuJoCo only skips contacts between a body and its parent. The rocker is on another branch of
   * the tree than the crank and the coupler, so the links would collide at the pins. Contacts with
   * the base and with other bodies stay on.
   *
   * @return children of a {@code <contact>} element
   */
  public String contactExcludesMjcf() {
    return exclude("coupler_rocker", couplerBodyName()) + exclude("crank_rocker", crankBodyName());
  }

  private String exclude(final String pair, final String otherBody) {
    return "<exclude name=\""
        + name
        + "_"
        + pair
        + "\" body1=\""
        + otherBody
        + "\" body2=\""
        + rockerBodyName()
        + "\"/>";
  }

  private static String openBody(
      final String bodyName, final double x, final double z, final double angleRadians) {
    // A quaternion means the same with every <compiler angle="...">. The axis is -Y.
    return "<body name=\""
        + bodyName
        + "\" pos=\""
        + x
        + " 0 "
        + z
        + "\" quat=\""
        + StrictMath.cos(0.5 * angleRadians)
        + " 0 "
        + -StrictMath.sin(0.5 * angleRadians)
        + " 0\"><joint name=\""
        + bodyName
        + "_joint\" type=\"hinge\" axis=\"0 -1 0\"/>";
  }

  private static void requirePositive(final double value, final String name) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and > 0");
    }
  }
}
