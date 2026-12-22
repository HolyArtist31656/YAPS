// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

/**
 * Reusable FRC field construction materials for MuJoCo 4.1.0.
 *
 * <p>Each preset names a {@link SurfaceMaterial}, which holds the numbers.
 */
public enum FieldMaterialPreset {
  /** 1/4-inch polycarbonate sheets (alliance glass, side walls, Hub funnels). */
  POLYCARBONATE(SurfaceMaterial.POLYCARBONATE),
  /** Low-friction HDPE chutes and hoppers. */
  HDPE(SurfaceMaterial.HDPE),
  /** Rigid aluminum framing and extrusions. */
  ALUMINUM(SurfaceMaterial.ALUMINUM),
  /** Carpeted plywood driveable ramps and Bumps. */
  PLYWOOD_BUMP(SurfaceMaterial.PLYWOOD_BUMP),
  /** Official FRC arena carpet with rolling resistance. */
  FRC_CARPET(SurfaceMaterial.FRC_CARPET),
  /** Energy-absorbing Hub backstop netting. */
  NETTING(SurfaceMaterial.NETTING);

  /**
   * MuJoCo contact priority of field geoms. It is above the default of 0 used by game pieces, so
   * the field material alone decides how a ball reacts to it. Robots use a higher priority still.
   */
  public static final int CONTACT_PRIORITY = 1;

  // A record of a String and doubles is immutable, but Error Prone wants an annotation to know
  // that.
  @SuppressWarnings("ImmutableEnumChecker")
  private final SurfaceMaterial surface;

  FieldMaterialPreset(final SurfaceMaterial surface) {
    this.surface = surface;
  }

  /**
   * Returns the contact properties behind this preset.
   *
   * @return surface material
   */
  public SurfaceMaterial surface() {
    return surface;
  }

  /**
   * Returns the MuJoCo {@code friction} attribute value.
   *
   * @return sliding, torsional and rolling friction, separated by spaces
   */
  public String friction() {
    return surface.friction();
  }

  /**
   * Returns the MuJoCo {@code solref} attribute value.
   *
   * @return the two contact stiffness and damping parameters, separated by a space
   */
  public String solref() {
    return surface.solref();
  }

  /**
   * Returns the MuJoCo {@code solimp} attribute value.
   *
   * @return contact impedance parameters, separated by spaces
   */
  public String solimp() {
    return surface.solimp();
  }

  /**
   * Returns the priority, friction, solref and solimp attributes of a field geom made of this
   * material.
   *
   * @return MJCF geom attributes, without leading or trailing space
   */
  public String contactAttributes() {
    return contactAttributes(surface);
  }

  /**
   * Returns the attributes of a field geom made of an adjusted material, such as carpet with the
   * friction of a season field manifest.
   *
   * @param material surface material
   * @return MJCF geom attributes, without leading or trailing space
   */
  public static String contactAttributes(final SurfaceMaterial material) {
    return "priority=\"" + CONTACT_PRIORITY + "\" " + material.contactAttributes();
  }
}
