// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

import java.util.Locale;
import java.util.Objects;

/**
 * Generates MuJoCo 4.1.0 {@code <flexcomp>} deformable foam game-piece MJCF scenes for deep
 * intake-compression and bounce-fidelity verification.
 */
public final class DeformableGamePieceMjcfBuilder {

  /** Standard FRC deformable game-piece material presets. */
  public enum FoamMaterialPreset {
    /** Soft open-cell foam (e.g. 2024 Note-like compression). */
    SOFT_FOAM(1.8e4, 0.30, 0.04, 0.235),
    /** Medium-density closed-cell foam sphere (e.g. 2026 FUEL-like ball). */
    MEDIUM_FOAM_SPHERE(4.5e4, 0.35, 0.02, 0.270),
    /** Stiffer compliant elastomer cube/cone. */
    STIFF_ELASTOMER(1.2e5, 0.38, 0.015, 0.350);

    private final double youngsModulusPa;
    private final double poissonRatio;
    private final double damping;
    private final double massKg;

    FoamMaterialPreset(
        final double youngsModulusPa,
        final double poissonRatio,
        final double damping,
        final double massKg) {
      this.youngsModulusPa = youngsModulusPa;
      this.poissonRatio = poissonRatio;
      this.damping = damping;
      this.massKg = massKg;
    }

    /**
     * Returns Young's modulus in Pascals.
     *
     * @return Young's modulus (Pa)
     */
    public double youngsModulusPa() {
      return youngsModulusPa;
    }

    /**
     * Returns Poisson's ratio in {@code (0, 0.49)}.
     *
     * @return Poisson's ratio
     */
    public double poissonRatio() {
      return poissonRatio;
    }

    /**
     * Returns structural viscoelastic damping factor.
     *
     * @return damping factor
     */
    public double damping() {
      return damping;
    }

    /**
     * Returns default game-piece mass in kilograms.
     *
     * @return mass in kg
     */
    public double massKg() {
      return massKg;
    }
  }

  private double radiusMeters = 0.09;
  private double dropHeightMeters = 0.60;
  private double youngsModulusPa = FoamMaterialPreset.MEDIUM_FOAM_SPHERE.youngsModulusPa();
  private double poissonRatio = FoamMaterialPreset.MEDIUM_FOAM_SPHERE.poissonRatio();
  private double damping = FoamMaterialPreset.MEDIUM_FOAM_SPHERE.damping();
  private double massKg = FoamMaterialPreset.MEDIUM_FOAM_SPHERE.massKg();
  private int gridResolution = 3;

  private DeformableGamePieceMjcfBuilder() {}

  /**
   * Starts a new MuJoCo 4.1.0 {@code <flexcomp>} deformable game-piece builder.
   *
   * @return fresh builder instance
   */
  public static DeformableGamePieceMjcfBuilder create() {
    return new DeformableGamePieceMjcfBuilder();
  }

  /**
   * Applies a standard FRC foam material preset.
   *
   * @param preset foam material preset
   * @return this builder
   */
  public DeformableGamePieceMjcfBuilder withMaterialPreset(final FoamMaterialPreset preset) {
    Objects.requireNonNull(preset, "preset must not be null");
    this.youngsModulusPa = preset.youngsModulusPa();
    this.poissonRatio = preset.poissonRatio();
    this.damping = preset.damping();
    this.massKg = preset.massKg();
    return this;
  }

  /**
   * Sets the nominal radius and initial drop height above the carpet.
   *
   * @param radiusMeters game-piece radius in meters
   * @param dropHeightMeters initial center Z height in meters
   * @return this builder
   */
  public DeformableGamePieceMjcfBuilder withGeometry(
      final double radiusMeters, final double dropHeightMeters) {
    if (!Double.isFinite(radiusMeters) || radiusMeters <= 0.0) {
      throw new IllegalArgumentException("radiusMeters must be finite and > 0");
    }
    if (!Double.isFinite(dropHeightMeters) || dropHeightMeters <= radiusMeters) {
      throw new IllegalArgumentException("dropHeightMeters must exceed radiusMeters");
    }
    this.radiusMeters = radiusMeters;
    this.dropHeightMeters = dropHeightMeters;
    return this;
  }

  /**
   * Sets the volumetric tetrahedral grid resolution per axis ({@code 2..5}).
   *
   * @param count nodes per axis
   * @return this builder
   */
  public DeformableGamePieceMjcfBuilder withGridResolution(final int count) {
    if (count < 2 || count > 5) {
      throw new IllegalArgumentException("gridResolution must be in [2, 5]");
    }
    this.gridResolution = count;
    return this;
  }

  /**
   * Builds a complete MuJoCo 4.1.0 MJCF XML scene containing a floor plane and a {@code <flexcomp>}
   * deformable game piece.
   *
   * @return valid MuJoCo 4.1.0 MJCF XML string
   */
  public String buildMjcf() {
    double spacing = (2.0 * radiusMeters) / (gridResolution - 1);
    return String.format(
        Locale.ROOT,
        "<mujoco model=\"yaps_deformable_gamepiece\">"
            + "<option timestep=\"0.001\" gravity=\"0 0 -9.80665\" integrator=\"implicitfast\"/>"
            + "<worldbody>"
            + "<geom name=\"carpet\" type=\"plane\" size=\"4 4 0.1\" friction=\"1.0 0.01 0.0005\"/>"
            + "<flexcomp name=\"foam_piece\" type=\"grid\""
            + " count=\"%d %d %d\" spacing=\"%.4f %.4f %.4f\""
            + " pos=\"0 0 %.4f\" radius=\"0.012\" dim=\"3\" mass=\"%.4f\" dof=\"full\">"
            + "<contact condim=\"3\" solref=\"0.01 1\" solimp=\"0.9 0.95 0.001\""
            + " selfcollide=\"none\"/>"
            + "<elasticity young=\"%.1f\" poisson=\"%.3f\" damping=\"%.4f\"/>"
            + "</flexcomp>"
            + "</worldbody>"
            + "</mujoco>",
        gridResolution,
        gridResolution,
        gridResolution,
        spacing,
        spacing,
        spacing,
        dropHeightMeters,
        massKg,
        youngsModulusPa,
        poissonRatio,
        damping);
  }
}
