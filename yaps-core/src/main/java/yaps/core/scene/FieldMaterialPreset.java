// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

/** Reusable FRC field construction material contact profiles for MuJoCo 4.1.0. */
public enum FieldMaterialPreset {
  /** 1/4-inch polycarbonate sheets (alliance glass, side walls, Hub funnels). */
  POLYCARBONATE("0.35 0.005 0.002", "0.035 0.55", "0.82 0.94 0.012"),
  /** Low-friction HDPE chutes and hoppers. */
  HDPE("0.22 0.004 0.002", "0.025 0.65", "0.86 0.95 0.008"),
  /** Rigid aluminum framing and extrusions. */
  ALUMINUM("0.45 0.005 0.003", "0.008 0.85", "0.92 0.98 0.002"),
  /** Carpeted plywood driveable ramps and Bumps. */
  PLYWOOD_BUMP("0.72 0.010 0.005", "0.015 0.80", "0.90 0.96 0.003"),
  /** Official FRC arena carpet with rolling resistance. */
  FRC_CARPET("0.55 0.015 0.035", "0.015 0.72", "0.90 0.95 0.001"),
  /** Soft energy-absorbing Hub backstop netting. */
  NETTING("0.80 0.010 0.010", "0.090 0.95", "0.45 0.75 0.040");

  private final String friction;
  private final String solref;
  private final String solimp;

  FieldMaterialPreset(final String friction, final String solref, final String solimp) {
    this.friction = friction;
    this.solref = solref;
    this.solimp = solimp;
  }

  /**
   * Returns MuJoCo friction attribute string.
   *
   * @return friction
   */
  public String friction() {
    return friction;
  }

  /**
   * Returns MuJoCo solref attribute string.
   *
   * @return solref
   */
  public String solref() {
    return solref;
  }

  /**
   * Returns MuJoCo solimp attribute string.
   *
   * @return solimp
   */
  public String solimp() {
    return solimp;
  }
}
