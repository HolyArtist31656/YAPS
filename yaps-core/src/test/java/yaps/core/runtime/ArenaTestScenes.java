// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.List;
import org.jspecify.annotations.Nullable;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.field.SeasonFieldRegistry;
import yaps.core.field.StandardArenaFieldProvider;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.scene.ArenaFieldSpec;
import yaps.spi.SeasonFieldManifest;

/** Opens the exact arena model of {@link YapsWorld} so that a test can watch every 2 ms step. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class ArenaTestScenes {

  static final double STEP_SECONDS = 0.002;
  static final double RADIUS = ProjectileAerodynamicsPreset.FUEL_SPHERE.radiusMeters();
  static final double MASS = ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms();

  /** Body index of the first game piece in a one-robot arena. */
  static final int FIRST_BALL = 1;

  private ArenaTestScenes() {}

  static SeasonFieldManifest manifest() {
    return SeasonFieldRegistry.discover()
        .findByIdentifier(StandardArenaFieldProvider.SEASON_ID)
        .orElseThrow()
        .manifest();
  }

  static ArenaFieldSpec rebuiltField() {
    return ArenaFieldSpec.rebuilt2026Default(16.54, 8.07);
  }

  static String mjcf(
      final int balls,
      final @Nullable ArenaFieldSpec field,
      final GamePieceVariationSpec variation,
      final long seed) {
    return new ArenaMjcf(
            manifest(),
            STEP_SECONDS,
            55.0,
            RobotSimulationConfig.DEFAULT_CENTER_OF_MASS_HEIGHT_METERS,
            1,
            null,
            balls,
            RADIUS,
            MASS,
            List.of(),
            field == null ? null : field.toFieldConfig(16.54, 8.07),
            "",
            true,
            variation,
            seed)
        .build();
  }

  static NativePhysicsBridge open(final String mjcf) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            NativeLibraryTestSupport.requireMujoco(),
            SimulationWorldConfig.builder().withSubstepSeconds(STEP_SECONDS).build());
    bridge.loadMjcf(mjcf);
    return bridge;
  }
}
