// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import java.util.List;
import java.util.Objects;
import java.util.Optional;
import org.jspecify.annotations.Nullable;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Time;
import yaps.core.aerodynamics.AerodynamicsMode;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.config.RobotSimConfig;
import yaps.core.config.TankRobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.field.ArenaFieldProvider;
import yaps.core.field.FieldOrigin;
import yaps.core.field.SeasonFieldRegistry;
import yaps.core.field.StandardArenaFieldProvider;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.telemetry.SimWorldTelemetrySink;
import yaps.core.telemetry.TelemetryVerbosity;
import yaps.spi.SeasonFieldManifest;
import yaps.spi.SeasonFieldManifest.FieldObstacle;
import yaps.spi.SeasonFieldProvider;

/**
 * Describes the world around your robot: other robots, game pieces, the field and telemetry.
 *
 * <pre>{@code
 * SimWorld world =
 *     new SimWorld(
 *         new SimWorldConfig(robotConfig)
 *             .withSeasonField("rebuilt")
 *             .withRobotCount(6)
 *             .withGamePieceCount(100)
 *             .withTelemetry("YAPS", TelemetryVerbosity.MID));
 * }</pre>
 *
 * <p>By default the world holds one robot on a walled field, without game pieces or telemetry. A
 * world copies the values when it is created, so later changes do not reach it.
 */
@SuppressWarnings("deprecation") // ArenaObstacle and the robot limit belong to YapsWorld.
public final class SimWorldConfig {

  private final RobotSimConfig robotConfig;
  private boolean headless;
  private boolean nativeRequired;
  private boolean determinismLocked;
  private int robotCount = 1;
  private int gamePieceCount;
  private @Nullable Distance gamePieceRadius;
  private @Nullable Mass gamePieceMass;
  private AerodynamicsMode aerodynamics = AerodynamicsMode.LINEAR_MAGNUS;
  private SeasonFieldProvider seasonField = new StandardArenaFieldProvider();
  private @Nullable ArenaFieldConfig field;
  private @Nullable ArenaFieldSpec fieldSpec;
  private List<FieldObstacle> obstacles = List.of();
  private List<YapsWorld.ArenaObstacle> arenaObstacles = List.of();
  private @Nullable String telemetryName;
  private @Nullable TelemetryVerbosity telemetryVerbosity;
  private @Nullable SimWorldTelemetrySink telemetrySink;
  private FieldOrigin fieldOrigin = FieldOrigin.CENTER_RED;
  private Time gamePiecePeriod = Milliseconds.of(20.0);

  /**
   * Creates a config for a world with one robot.
   *
   * @param robotConfig your robot; all other robots have the same mass, size and wheels
   */
  public SimWorldConfig(final RobotSimConfig robotConfig) {
    this.robotConfig = Objects.requireNonNull(robotConfig, "robotConfig must not be null");
  }

  /**
   * Chooses to run without MuJoCo, for example on a computer without the native library.
   *
   * <p>Robot 0 then drives on an endless flat carpet. There are no collisions and no tipping, and
   * the other robots and the game pieces stay where you put them.
   *
   * @param enabled {@code true} to never load the native library
   * @return this config
   */
  public SimWorldConfig withHeadless(final boolean enabled) {
    this.headless = enabled;
    return this;
  }

  /**
   * Chooses what happens when the native library is missing. Set this to {@code true} in tests that
   * rely on collisions.
   *
   * @param required {@code true} to throw an exception, {@code false} to log a warning and continue
   *     headless
   * @return this config
   */
  public SimWorldConfig withNativeRequired(final boolean required) {
    this.nativeRequired = required;
    return this;
  }

  /**
   * Locks the physics to this config, for runs that have to be repeatable, such as tests and
   * replays.
   *
   * <p>Creating the world then fails if a telemetry sink has live tuning on, and {@link
   * SimWorld#setBrownoutVoltage} and {@link SimWorld#setCarpetFrictionScale} throw an exception.
   *
   * @param locked {@code true} to refuse changes while the world runs; the default is {@code false}
   * @return this config
   */
  public SimWorldConfig withDeterminismLock(final boolean locked) {
    this.determinismLocked = locked;
    return this;
  }

  /**
   * Sets the number of robots. Robot 0 is yours. Only it has a battery, motors and an IMU.
   *
   * @param count number of robots, from 1 to 6
   * @return this config
   */
  public SimWorldConfig withRobotCount(final int count) {
    if (count < 1 || count > YapsWorld.MAX_ARENA_ROBOTS) {
      throw new RobotSimConfigurationException(
          "SimWorldConfig.withRobotCount(int)",
          "needs 1 to " + YapsWorld.MAX_ARENA_ROBOTS + " robots, but got " + count);
    }
    this.robotCount = count;
    return this;
  }

  /**
   * Sets the number of game pieces. They start parked outside the field, ready to be placed or
   * launched.
   *
   * @param count number of game pieces, zero or more
   * @return this config
   */
  public SimWorldConfig withGamePieceCount(final int count) {
    if (count < 0) {
      throw new RobotSimConfigurationException(
          "SimWorldConfig.withGamePieceCount(int)",
          "needs zero or more game pieces, but got " + count);
    }
    this.gamePieceCount = count;
    return this;
  }

  /**
   * Sets the radius of the round game pieces. The default comes from the season field, or is the
   * 2026 FUEL ball.
   *
   * @param radius radius, above zero
   * @return this config
   */
  public SimWorldConfig withGamePieceRadius(final Distance radius) {
    String method = "SimWorldConfig.withGamePieceRadius(Distance)";
    requirePositive(method, requireValue(method, radius).in(Meters), "m");
    this.gamePieceRadius = radius;
    return this;
  }

  /**
   * Sets the mass of one game piece. The default comes from the season field, or is the 2026 FUEL
   * ball.
   *
   * @param mass mass, above zero
   * @return this config
   */
  public SimWorldConfig withGamePieceMass(final Mass mass) {
    String method = "SimWorldConfig.withGamePieceMass(Mass)";
    requirePositive(method, requireValue(method, mass).in(Kilograms), "kg");
    this.gamePieceMass = mass;
    return this;
  }

  /**
   * Selects how spin bends the flight of the game pieces.
   *
   * @param mode the default is {@link AerodynamicsMode#LINEAR_MAGNUS}. Use {@link
   *     AerodynamicsMode#SATURATING_NATHAN} for shots with more than about 75 rad/s of backspin
   * @return this config
   */
  public SimWorldConfig withAerodynamics(final AerodynamicsMode mode) {
    this.aerodynamics = requireValue("SimWorldConfig.withAerodynamics(AerodynamicsMode)", mode);
    return this;
  }

  /**
   * Selects the field of a season, with everything that stands on it.
   *
   * <p>YAPS has {@code "rebuilt"} for 2026. Your own field pack works too, once it is listed in a
   * {@code META-INF/services/yaps.spi.SeasonFieldProvider} file. Without this method, the field is
   * a 16.54 m by 8.21 m carpet with four rigid walls.
   *
   * @param fieldId name of the field pack, its {@link SeasonFieldProvider#seasonIdentifier()}
   * @return this config
   */
  public SimWorldConfig withSeasonField(final String fieldId) {
    String method = "SimWorldConfig.withSeasonField(String)";
    requireValue(method, fieldId);
    SeasonFieldRegistry registry = SeasonFieldRegistry.discover();
    this.seasonField =
        registry
            .findByIdentifier(fieldId)
            .orElseThrow(
                () ->
                    new RobotSimConfigurationException(
                        method,
                        "there is no field pack '"
                            + fieldId
                            + "'. Installed field packs: "
                            + registry.availableIdentifiers()));
    return this;
  }

  /**
   * Uses a field pack that you created yourself. It does not have to be registered anywhere.
   *
   * @param provider field pack
   * @return this config
   */
  public SimWorldConfig withSeasonField(final SeasonFieldProvider provider) {
    this.seasonField =
        requireValue("SimWorldConfig.withSeasonField(SeasonFieldProvider)", provider);
    return this;
  }

  /**
   * Sets bending walls, ramps, scoring funnels and nets. They replace those of the season field.
   *
   * @param fieldConfig field structures, always measured from the blue origin
   * @return this config
   */
  public SimWorldConfig withField(final ArenaFieldConfig fieldConfig) {
    this.field = requireValue("SimWorldConfig.withField(ArenaFieldConfig)", fieldConfig);
    this.fieldSpec = null;
    return this;
  }

  /**
   * Adds flexing walls, ramps and scoring funnels.
   *
   * @param spec field structures
   * @return this config
   * @deprecated Use {@link #withSeasonField(String)} for the 2026 field, or {@link
   *     #withField(ArenaFieldConfig)}.
   */
  @Deprecated
  public SimWorldConfig withField(final ArenaFieldSpec spec) {
    String method = "SimWorldConfig.withField(ArenaFieldSpec)";
    for (ArenaFieldSpec.HubFunnel funnel : requireValue(method, spec).funnels()) {
      if (!funnel.alliance().equalsIgnoreCase("BLUE")
          && !funnel.alliance().equalsIgnoreCase("RED")) {
        throw new RobotSimConfigurationException(
            method,
            "funnel '"
                + funnel.name()
                + "' needs the alliance BLUE or RED, but has '"
                + funnel.alliance()
                + "'");
      }
    }
    this.fieldSpec = spec;
    this.field = null;
    return this;
  }

  /**
   * Adds solid boxes to the field, in addition to those of the season field. A second call replaces
   * the boxes of the first one.
   *
   * @param boxes boxes that robots and game pieces collide with, always measured from the blue
   *     origin
   * @return this config
   */
  public SimWorldConfig withObstacles(final FieldObstacle... boxes) {
    this.obstacles = List.of(requireValue("SimWorldConfig.withObstacles(FieldObstacle...)", boxes));
    this.arenaObstacles = List.of();
    return this;
  }

  /**
   * Adds solid boxes to the field.
   *
   * @param boxes boxes that robots and game pieces collide with
   * @return this config
   * @deprecated Use {@link #withObstacles(FieldObstacle...)}.
   */
  @Deprecated
  public SimWorldConfig withObstacles(final List<YapsWorld.ArenaObstacle> boxes) {
    String method = "SimWorldConfig.withObstacles(List)";
    List<YapsWorld.ArenaObstacle> copy = List.copyOf(requireValue(method, boxes));
    try {
      this.obstacles = YapsWorld.toFieldObstacles(copy);
    } catch (IllegalArgumentException ex) {
      throw new RobotSimConfigurationException(method, String.valueOf(ex.getMessage()));
    }
    this.arenaObstacles = copy;
    return this;
  }

  /**
   * Publishes the world to NetworkTables on every {@link SimWorld#updateTelemetry()}.
   *
   * <p>This needs {@code yaps-adapters}, which the YAPS vendordep installs. Without it, the world
   * logs a warning and publishes nothing.
   *
   * @param tableName table to publish under, usually {@code "YAPS"}
   * @param verbosity how much to publish
   * @return this config
   */
  public SimWorldConfig withTelemetry(final String tableName, final TelemetryVerbosity verbosity) {
    String method = "SimWorldConfig.withTelemetry(String, TelemetryVerbosity)";
    if (requireValue(method, tableName).isBlank()) {
      throw new RobotSimConfigurationException(method, "needs a table name that is not blank");
    }
    this.telemetryVerbosity = requireValue(method, verbosity);
    this.telemetryName = tableName;
    return this;
  }

  /**
   * Sends the world to your own code on every {@link SimWorld#updateTelemetry()}, in addition to
   * {@link #withTelemetry}. The world closes the sink when it is closed.
   *
   * @param sink receiver
   * @return this config
   */
  public SimWorldConfig withTelemetrySink(final SimWorldTelemetrySink sink) {
    this.telemetrySink =
        requireValue("SimWorldConfig.withTelemetrySink(SimWorldTelemetrySink)", sink);
    return this;
  }

  /**
   * Selects the origin of all poses, velocities and spins that {@link SimWorld}, {@link SimRobot},
   * {@link SimGamePieces} and {@link SimFieldParts} take and return, and of the poses that {@link
   * #withTelemetry} publishes. A method that takes a {@link FieldOrigin} uses that one instead.
   *
   * <p>The field itself is always described from the blue origin: {@link #withObstacles}, {@link
   * #withField} and field packs do not change with this setting. A sink from {@link
   * #withTelemetrySink} has its own.
   *
   * @param origin origin that your robot code uses; the default is {@link FieldOrigin#CENTER_RED},
   *     as in WPILib 2027. Use {@link FieldOrigin#BLUE} for code that still measures from the blue
   *     corner
   * @return this config
   */
  public SimWorldConfig withFieldOrigin(final FieldOrigin origin) {
    this.fieldOrigin = requireValue("SimWorldConfig.withFieldOrigin(FieldOrigin)", origin);
    return this;
  }

  /**
   * Publishes game piece poses less often, which keeps logs of full matches small. With 504 game
   * pieces, 140 ms works well.
   *
   * @param period shortest simulated time between two updates, above zero; the default is 20 ms
   * @return this config
   */
  public SimWorldConfig withGamePiecePeriod(final Time period) {
    String method = "SimWorldConfig.withGamePiecePeriod(Time)";
    requirePositive(method, requireValue(method, period).in(Seconds), "s");
    this.gamePiecePeriod = period;
    return this;
  }

  /**
   * Returns the robot config.
   *
   * @return config passed to the constructor
   */
  public RobotSimConfig getRobotConfig() {
    return robotConfig;
  }

  /**
   * Returns whether the world never loads the native library.
   *
   * @return {@code true} for a headless world
   */
  public boolean isHeadless() {
    return headless;
  }

  /**
   * Returns whether a missing native library is an error.
   *
   * @return {@code true} if creating the world then throws
   */
  public boolean isNativeRequired() {
    return nativeRequired;
  }

  /**
   * Returns whether the physics settings are locked while the world runs.
   *
   * @return {@code true} if live tuning is refused
   */
  public boolean isDeterminismLocked() {
    return determinismLocked;
  }

  /**
   * Returns the number of robots.
   *
   * @return robot count
   */
  public int getRobotCount() {
    return robotCount;
  }

  /**
   * Returns the number of game pieces.
   *
   * @return game piece count
   */
  public int getGamePieceCount() {
    return gamePieceCount;
  }

  /**
   * Returns the radius of the game pieces.
   *
   * @return radius from {@link #withGamePieceRadius}, from the season field, or of a 2026 FUEL ball
   */
  public Distance getGamePieceRadius() {
    if (gamePieceRadius != null) {
      return gamePieceRadius;
    }
    return arenaProvider()
        .flatMap(ArenaFieldProvider::gamePieceRadius)
        .orElseGet(() -> Meters.of(ProjectileAerodynamicsPreset.FUEL_SPHERE.radiusMeters()));
  }

  /**
   * Returns the mass of one game piece.
   *
   * @return mass from {@link #withGamePieceMass}, from the season field, or of a 2026 FUEL ball
   */
  public Mass getGamePieceMass() {
    if (gamePieceMass != null) {
      return gamePieceMass;
    }
    return arenaProvider()
        .flatMap(ArenaFieldProvider::gamePieceMass)
        .orElseGet(() -> Kilograms.of(ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms()));
  }

  /**
   * Returns how spin bends the flight of the game pieces.
   *
   * @return aerodynamics mode
   */
  public AerodynamicsMode getAerodynamics() {
    return aerodynamics;
  }

  /**
   * Returns the field pack of the season.
   *
   * @return field pack from {@link #withSeasonField(String)}, or the default one
   */
  public SeasonFieldProvider getSeasonField() {
    return seasonField;
  }

  /**
   * Returns the bending walls, ramps, funnels and nets of the world.
   *
   * @return those from {@link #withField(ArenaFieldConfig)} or else of the season field, or empty
   *     for four rigid walls
   */
  public Optional<ArenaFieldConfig> getFieldConfig() {
    return chosenField().or(() -> arenaProvider().map(ArenaFieldProvider::arenaField));
  }

  /**
   * Returns the boxes from {@link #withObstacles(FieldObstacle...)}.
   *
   * @return immutable list, without the boxes of the season field
   */
  public List<FieldObstacle> getFieldObstacles() {
    return obstacles;
  }

  /**
   * Returns the field structures in the older format.
   *
   * @return value from {@link #withField(ArenaFieldSpec)}, or empty if the field was set in another
   *     way
   * @deprecated Use {@link #getFieldConfig()}.
   */
  @Deprecated
  public Optional<ArenaFieldSpec> getField() {
    return Optional.ofNullable(fieldSpec);
  }

  /**
   * Returns the solid boxes in the older format.
   *
   * @return boxes from {@link #withObstacles(List)}, or empty if they were set in another way
   * @deprecated Use {@link #getFieldObstacles()}.
   */
  @Deprecated
  public List<YapsWorld.ArenaObstacle> getObstacles() {
    return arenaObstacles;
  }

  /**
   * Returns the NetworkTables table name.
   *
   * @return name, or empty without {@link #withTelemetry}
   */
  public Optional<String> getTelemetryName() {
    return Optional.ofNullable(telemetryName);
  }

  /**
   * Returns how much to publish to NetworkTables.
   *
   * @return verbosity, or empty without {@link #withTelemetry}
   */
  public Optional<TelemetryVerbosity> getTelemetryVerbosity() {
    return Optional.ofNullable(telemetryVerbosity);
  }

  /**
   * Returns your own telemetry receiver.
   *
   * @return sink, or empty without {@link #withTelemetrySink}
   */
  public Optional<SimWorldTelemetrySink> getTelemetrySink() {
    return Optional.ofNullable(telemetrySink);
  }

  /**
   * Returns the origin that the world uses for robot code and for {@link #withTelemetry}.
   *
   * @return field origin
   */
  public FieldOrigin getFieldOrigin() {
    return fieldOrigin;
  }

  /**
   * Returns the shortest simulated time between two updates of the game piece poses.
   *
   * @return game piece period
   */
  public Time getGamePiecePeriod() {
    return gamePiecePeriod;
  }

  /** Returns the field structures set on this config, without those of the season field. */
  Optional<ArenaFieldConfig> chosenField() {
    if (fieldSpec != null) {
      SeasonFieldManifest manifest = seasonField.manifest();
      return Optional.of(
          fieldSpec.toFieldConfig(manifest.fieldLengthMeters(), manifest.fieldWidthMeters()));
    }
    return Optional.ofNullable(field);
  }

  /** Reads the season field and collects what the engine needs. */
  WorldSetup toWorldSetup() {
    return WorldSetup.of(
        robotConfig.toImmutableConfig(),
        robotConfig instanceof TankRobotSimConfig tank ? tank.toDriveLayout() : null,
        robotConfig.getCanBus(),
        seasonField,
        obstacles,
        chosenField().orElse(null),
        robotCount,
        gamePieceCount,
        getGamePieceRadius().in(Meters),
        getGamePieceMass().in(Kilograms),
        aerodynamics);
  }

  private Optional<ArenaFieldProvider> arenaProvider() {
    return seasonField instanceof ArenaFieldProvider provider
        ? Optional.of(provider)
        : Optional.empty();
  }

  private static <T> T requireValue(final String method, final @Nullable T value) {
    if (value == null) {
      throw new RobotSimConfigurationException(method, "needs a value, but got null");
    }
    return value;
  }

  private static void requirePositive(
      final String method, final double value, final String unitName) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new RobotSimConfigurationException(
          method, "needs a finite value above zero, but got " + value + " " + unitName);
    }
  }
}
