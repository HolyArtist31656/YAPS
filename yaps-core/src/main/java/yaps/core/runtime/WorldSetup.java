// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.List;
import java.util.Objects;
import java.util.stream.Stream;
import org.jspecify.annotations.Nullable;
import yaps.core.aerodynamics.AerodynamicsMode;
import yaps.core.bus.CanBusProfile;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.TankDriveLayout;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.ArenaFieldProvider;
import yaps.core.field.FieldOrigin;
import yaps.core.field.StandardArenaFieldProvider;
import yaps.core.sensors.AdvantageScopePoseBridge;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldManifest.FieldObstacle;
import yaps.spi.SeasonFieldProvider;

/**
 * Everything a {@link YapsWorld} is built from, with the season field pack already read.
 *
 * @param robot robot configuration
 * @param tank wheels and motors of a tank drive, or null for swerve
 * @param canBus timing of the CAN bus model
 * @param manifest size and carpet of the field
 * @param obstacles boxes of the field pack, then the extra ones
 * @param fieldFragment MJCF elements of the field pack, or an empty string
 * @param solidWalls whether the field gets four rigid walls if it has no bending ones
 * @param field bending walls, ramps and funnels, or null for four rigid walls
 * @param robotCount number of robots
 * @param gamePieceCount number of game pieces
 * @param gamePieceRadiusMeters game piece radius
 * @param gamePieceMassKilograms nominal game piece mass
 * @param aerodynamics how spin bends the flight of the game pieces
 */
@SuppressWarnings("deprecation") // The engine still uses RobotSimulationConfig.
record WorldSetup(
    RobotSimulationConfig robot,
    @Nullable TankDriveLayout tank,
    CanBusProfile canBus,
    SeasonFieldManifest manifest,
    List<FieldObstacle> obstacles,
    String fieldFragment,
    boolean solidWalls,
    @Nullable ArenaFieldConfig field,
    int robotCount,
    int gamePieceCount,
    double gamePieceRadiusMeters,
    double gamePieceMassKilograms,
    AerodynamicsMode aerodynamics) {

  /** Bodies a world always has room for, in addition to its robots and game pieces. */
  private static final int SPARE_BODIES = 48;

  /** Room for bodies in an MJCF fragment, whose number is not known before it is loaded. */
  private static final int FRAGMENT_BODIES = 1024;

  /**
   * Reads a field pack.
   *
   * @param tank wheels and motors of a tank drive, or null for swerve
   * @param extraObstacles boxes in addition to those of the pack
   * @param fieldOverride field structures that replace those of the pack, or null to keep them
   */
  static WorldSetup of(
      final RobotSimulationConfig robot,
      final @Nullable TankDriveLayout tank,
      final CanBusProfile canBus,
      final SeasonFieldProvider provider,
      final List<FieldObstacle> extraObstacles,
      final @Nullable ArenaFieldConfig fieldOverride,
      final int robotCount,
      final int gamePieceCount,
      final double gamePieceRadiusMeters,
      final double gamePieceMassKilograms,
      final AerodynamicsMode aerodynamics) {
    if (tank != null && tank.centerDropMeters() >= robot.wheelRadiusMeters()) {
      throw new RobotSimConfigurationException(
          "TankRobotSimConfig.withCenterDrop(Distance)",
          "needs a value below the wheel radius of "
              + robot.wheelRadiusMeters()
              + " m, but got "
              + tank.centerDropMeters()
              + " m");
    }
    SeasonFieldManifest manifest = provider.manifest();
    ArenaFieldConfig field = fieldOverride;
    if (field == null && provider instanceof ArenaFieldProvider arenaProvider) {
      field = arenaProvider.arenaField();
    }
    // The default arena has always been open carpet. The two pillars it lists would change every
    // existing simulation, and they would stand inside the funnels of a 2026 field.
    boolean openCarpet = provider instanceof StandardArenaFieldProvider;
    String fragment =
        openCarpet
            ? ""
            : Objects.requireNonNull(
                    provider.mjcfFieldFragment(),
                    "mjcfFieldFragment() must return an empty string instead of null")
                .strip();
    return new WorldSetup(
        robot,
        tank,
        canBus,
        manifest,
        openCarpet
            ? List.copyOf(extraObstacles)
            : Stream.concat(manifest.obstacles().stream(), extraObstacles.stream()).toList(),
        fragment,
        provider.hasSolidWalls(),
        field,
        robotCount,
        gamePieceCount,
        gamePieceRadiusMeters,
        gamePieceMassKilograms,
        aerodynamics);
  }

  /** Returns the MJCF of the arena with the first {@code builtInRobots} robots in it. */
  String mjcf(final double stepSeconds, final int builtInRobots) {
    return new ArenaMjcf(
            manifest,
            stepSeconds,
            robot.chassisMassKilograms(),
            robot.centerOfMassHeightMeters(),
            builtInRobots,
            tank == null
                ? null
                : new ArenaMjcf.TankWheels(
                    tank.axleSpacingMeters(),
                    0.5 * robot.trackWidthMeters(),
                    robot.wheelRadiusMeters(),
                    tank.centerDropMeters()),
            gamePieceCount,
            gamePieceRadiusMeters,
            gamePieceMassKilograms,
            obstacles,
            field,
            fieldFragment,
            solidWalls,
            robot.gamePieceVariation(),
            robot.deterministicSeed())
        .build();
  }

  int maxBodies() {
    int panels = perimeterWalls() + funnelPanels();
    return Math.max(64, robotCount + gamePieceCount + Math.max(SPARE_BODIES, panels))
        + (fieldFragment.isEmpty() ? 0 : FRAGMENT_BODIES);
  }

  /**
   * Returns the pose converter for the space between the walls.
   *
   * <p>Bending walls stand where {@link #field} says, and that can differ from the field pack. The
   * 2026 walls are 8.07 m apart, also on the 8.21 m wide default field.
   */
  AdvantageScopePoseBridge poseBridge() {
    return new AdvantageScopePoseBridge(lengthBetweenWalls(), widthBetweenWalls());
  }

  /** Returns the converter for values that robot code measures from an origin. */
  FieldFrame fieldFrame(final FieldOrigin origin) {
    return FieldFrame.of(origin, lengthBetweenWalls(), widthBetweenWalls());
  }

  private double lengthBetweenWalls() {
    return field != null && field.perimeter() != null
        ? field.fieldLengthMeters()
        : manifest.fieldLengthMeters();
  }

  private double widthBetweenWalls() {
    return field != null && field.perimeter() != null
        ? field.fieldWidthMeters()
        : manifest.fieldWidthMeters();
  }

  /** Returns the number of walls that bend. */
  int perimeterWalls() {
    return field != null && field.perimeter() != null ? 4 : 0;
  }

  /** Returns the number of funnel panels and nets. */
  int funnelPanels() {
    return field == null ? 0 : 6 * field.funnels().size() + field.backstopNets().size();
  }

  List<ArenaFieldConfig.FieldRamp> ramps() {
    return field == null ? List.of() : field.ramps();
  }

  List<ArenaFieldConfig.ScoringFunnel> funnels() {
    return field == null ? List.of() : field.funnels();
  }
}
