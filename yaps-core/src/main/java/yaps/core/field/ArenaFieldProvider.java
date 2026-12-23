// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.field;

import java.util.Optional;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import yaps.spi.SeasonFieldProvider;

/**
 * A season field pack that also brings bending walls, ramps, scoring funnels, or its game piece.
 *
 * <p>Implement this instead of {@link SeasonFieldProvider} if your field has them. Register it in
 * the same {@code META-INF/services/yaps.spi.SeasonFieldProvider} file.
 */
public interface ArenaFieldProvider extends SeasonFieldProvider {

  /**
   * Returns the field parts that bend, that robots drive over, or that score game pieces.
   *
   * @return field parts, with the same length and width as the {@link #manifest()}
   */
  ArenaFieldConfig arenaField();

  /**
   * Returns the radius of this season's game piece.
   *
   * @return radius, or empty to keep the default of {@code SimWorldConfig}
   */
  default Optional<Distance> gamePieceRadius() {
    return Optional.empty();
  }

  /**
   * Returns the mass of this season's game piece.
   *
   * @return mass, or empty to keep the default of {@code SimWorldConfig}
   */
  default Optional<Mass> gamePieceMass() {
    return Optional.empty();
  }
}
