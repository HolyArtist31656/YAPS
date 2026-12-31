// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.fieldpack.rebuilt;

/**
 * How closely the Towers of the 2026 field follow the real ones.
 *
 * <p>Pass it to {@link RebuiltSeasonFieldProvider#RebuiltSeasonFieldProvider(ClimbDetail)}. Both
 * shapes reach {@link RebuiltField#TOWER_REACH} from the alliance wall.
 */
public enum ClimbDetail {
  /**
   * Three round steel rungs on two uprights, so that a custom robot can hang from them. A robot or
   * a ball can also get in between the parts.
   */
  HIGH_FIDELITY,

  /**
   * One solid box around each Tower. This is the default. Robots cannot climb it, and it has the
   * fewest contacts to compute.
   */
  FAST_BOUNDING_BOX
}
