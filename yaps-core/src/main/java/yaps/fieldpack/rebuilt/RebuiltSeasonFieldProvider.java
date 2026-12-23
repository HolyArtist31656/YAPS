// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.fieldpack.rebuilt;

import static org.wpilib.units.Units.Meters;

import java.util.Optional;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.ArenaFieldProvider;
import yaps.spi.SeasonFieldManifest;

/**
 * Field pack of the 2026 game REBUILT, found under the name {@link RebuiltField#FIELD_ID}.
 *
 * <p>Use {@code SimWorldConfig.withSeasonField("rebuilt")} instead of creating one yourself.
 */
public final class RebuiltSeasonFieldProvider implements ArenaFieldProvider {

  private static final double CARPET_FRICTION = 1.10;
  private static final int APRIL_TAG_COUNT = 32;

  /** SHA-256 of the file that tools/field-baker writes for the two Towers. */
  private static final String TOWER_ASSET_DIGEST =
      "c4dbd1d4ad1aad9533fd8ac6c20ccf1c9346b9f57b1b23973c39a7856db49ce5";

  private final SeasonFieldManifest manifest =
      new SeasonFieldManifest(
          RebuiltField.FIELD_ID,
          "2026 REBUILT",
          RebuiltField.FIELD_LENGTH.in(Meters),
          RebuiltField.FIELD_WIDTH.in(Meters),
          CARPET_FRICTION,
          APRIL_TAG_COUNT,
          TOWER_ASSET_DIGEST,
          RebuiltField.defaultObstacles());

  private final ArenaFieldConfig arenaField = RebuiltField.createConfig();

  /** Creates the field pack. {@link java.util.ServiceLoader} needs this constructor. */
  public RebuiltSeasonFieldProvider() {}

  @Override
  public String seasonIdentifier() {
    return RebuiltField.FIELD_ID;
  }

  @Override
  public SeasonFieldManifest manifest() {
    return manifest;
  }

  /** Returns an empty string, because the manifest and {@link #arenaField()} hold everything. */
  @Override
  public String mjcfFieldFragment() {
    return "";
  }

  @Override
  public ArenaFieldConfig arenaField() {
    return arenaField;
  }

  @Override
  public Optional<Distance> gamePieceRadius() {
    return Optional.of(RebuiltField.FUEL_RADIUS);
  }

  @Override
  public Optional<Mass> gamePieceMass() {
    return Optional.of(RebuiltField.FUEL_MASS);
  }
}
