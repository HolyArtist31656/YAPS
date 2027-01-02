// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.aerodynamics;

/** How spin bends the flight of the game pieces in a world. Drag is the same in every mode. */
public enum AerodynamicsMode {

  /**
   * The lift of MuJoCo, which grows with the spin without a limit. It is fitted to shots at 10 m/s
   * with up to 75 rad/s of backspin. Balls with more spin fly too far.
   */
  LINEAR_MAGNUS,

  /**
   * A lift that levels off at high spin, as in {@link ProjectileAerodynamicsModel}. Use it for
   * shooters with a lot of backspin.
   */
  SATURATING_NATHAN
}
