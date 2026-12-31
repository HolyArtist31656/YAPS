// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.fieldpack.rebuilt;

import static org.wpilib.units.Units.Meters;

import java.util.Objects;
import java.util.Optional;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.ArenaFieldProvider;
import yaps.spi.SeasonFieldManifest;

/**
 * Field pack of the 2026 game REBUILT, found under the name {@link RebuiltField#FIELD_ID}.
 *
 * <p>Use {@code SimWorldConfig.withSeasonField("rebuilt")} for the usual field. Create one yourself
 * only to choose the shape of the Towers:
 *
 * <pre>{@code
 * new SimWorldConfig(robot)
 *     .withSeasonField(new RebuiltSeasonFieldProvider(ClimbDetail.HIGH_FIDELITY));
 * }</pre>
 */
public final class RebuiltSeasonFieldProvider implements ArenaFieldProvider {

  private static final double CARPET_FRICTION = 1.10;
  private static final int APRIL_TAG_COUNT = 32;

  /** SHA-256 of the file that tools/field-baker writes for the two Tower boxes. */
  private static final String TOWER_BOXES_DIGEST =
      "7bbb72c5ffd587c6b2e7bf0e34b462d72f6180f17ac2f94dffe89bd04613a3c5";

  /** SHA-256 of the same file without any box, because the detailed Towers are MJCF. */
  private static final String NO_BOXES_DIGEST =
      "68ab93af760aeec4ba2e638e9e99764e128473413ca3a01456b44366facf16e1";

  private final ClimbDetail climbDetail;
  private final SeasonFieldManifest manifest;
  private final ArenaFieldConfig arenaField = RebuiltField.createConfig();

  /**
   * Creates the field pack with {@link ClimbDetail#FAST_BOUNDING_BOX}. {@link
   * java.util.ServiceLoader} needs this constructor.
   */
  public RebuiltSeasonFieldProvider() {
    this(ClimbDetail.FAST_BOUNDING_BOX);
  }

  /**
   * Creates the field pack with a choice of Towers.
   *
   * @param climbDetail shape of the Towers
   */
  public RebuiltSeasonFieldProvider(final ClimbDetail climbDetail) {
    this.climbDetail = Objects.requireNonNull(climbDetail, "climbDetail must not be null");
    this.manifest =
        new SeasonFieldManifest(
            RebuiltField.FIELD_ID,
            "2026 REBUILT",
            RebuiltField.FIELD_LENGTH.in(Meters),
            RebuiltField.FIELD_WIDTH.in(Meters),
            CARPET_FRICTION,
            APRIL_TAG_COUNT,
            climbDetail == ClimbDetail.FAST_BOUNDING_BOX ? TOWER_BOXES_DIGEST : NO_BOXES_DIGEST,
            RebuiltField.towerObstacles(climbDetail));
  }

  /**
   * Returns the shape of the Towers.
   *
   * @return level of detail from the constructor
   */
  public ClimbDetail climbDetail() {
    return climbDetail;
  }

  @Override
  public String seasonIdentifier() {
    return RebuiltField.FIELD_ID;
  }

  @Override
  public SeasonFieldManifest manifest() {
    return manifest;
  }

  /** Returns the parts of the Towers, or an empty string if they are boxes in the manifest. */
  @Override
  public String mjcfFieldFragment() {
    return RebuiltField.towerMjcf(climbDetail);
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
