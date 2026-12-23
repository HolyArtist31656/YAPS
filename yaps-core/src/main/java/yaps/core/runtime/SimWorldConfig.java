// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import java.util.List;
import java.util.Locale;
import java.util.Objects;
import java.util.Optional;
import org.jspecify.annotations.Nullable;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Time;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.config.RobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.AllianceColor;
import yaps.core.field.FieldOrigin;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.telemetry.SimWorldTelemetrySink;
import yaps.core.telemetry.TelemetryVerbosity;

/**
 * Describes the world around your robot: other robots, game pieces, the field and telemetry.
 *
 * <pre>{@code
 * SimWorld world =
 *     new SimWorld(
 *         new SimWorldConfig(robotConfig)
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
  private int robotCount = 1;
  private int gamePieceCount;
  private Distance gamePieceRadius =
      Meters.of(ProjectileAerodynamicsPreset.FUEL_SPHERE.radiusMeters());
  private Mass gamePieceMass =
      Kilograms.of(ProjectileAerodynamicsPreset.FUEL_SPHERE.massKilograms());
  private @Nullable ArenaFieldSpec field;
  private List<YapsWorld.ArenaObstacle> obstacles = List.of();
  private @Nullable String telemetryName;
  private @Nullable TelemetryVerbosity telemetryVerbosity;
  private @Nullable SimWorldTelemetrySink telemetrySink;
  private FieldOrigin fieldOrigin = FieldOrigin.BLUE;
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
   * Sets the radius of the round game pieces. The default is the 2026 FUEL ball.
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
   * Sets the mass of one game piece. The default is the 2026 FUEL ball.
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
   * Adds flexing walls, ramps and scoring funnels. Without it, the field has four rigid walls.
   *
   * @param fieldSpec field structures
   * @return this config
   */
  public SimWorldConfig withField(final ArenaFieldSpec fieldSpec) {
    String method = "SimWorldConfig.withField(ArenaFieldSpec)";
    for (ArenaFieldSpec.HubFunnel funnel : requireValue(method, fieldSpec).funnels()) {
      if (allianceOf(funnel).isEmpty()) {
        throw new RobotSimConfigurationException(
            method,
            "funnel '"
                + funnel.name()
                + "' needs the alliance BLUE or RED, but has '"
                + funnel.alliance()
                + "'");
      }
    }
    this.field = fieldSpec;
    return this;
  }

  /**
   * Adds solid boxes to the field.
   *
   * @param boxes boxes that robots and game pieces collide with
   * @return this config
   */
  public SimWorldConfig withObstacles(final List<YapsWorld.ArenaObstacle> boxes) {
    this.obstacles = List.copyOf(requireValue("SimWorldConfig.withObstacles(List)", boxes));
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
   * Selects the origin of the poses that {@link #withTelemetry} publishes. It does not change what
   * the methods of {@link SimWorld} return.
   *
   * @param origin origin that matches your AdvantageScope field; the default is {@link
   *     FieldOrigin#BLUE}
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
   * @return radius
   */
  public Distance getGamePieceRadius() {
    return gamePieceRadius;
  }

  /**
   * Returns the mass of one game piece.
   *
   * @return mass
   */
  public Mass getGamePieceMass() {
    return gamePieceMass;
  }

  /**
   * Returns the field structures.
   *
   * @return field, or empty for four rigid walls
   */
  public Optional<ArenaFieldSpec> getField() {
    return Optional.ofNullable(field);
  }

  /**
   * Returns the solid boxes on the field.
   *
   * @return immutable list of boxes
   */
  public List<YapsWorld.ArenaObstacle> getObstacles() {
    return obstacles;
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
   * Returns the origin of published poses.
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

  /** Reads the alliance of a funnel, which is text in {@link ArenaFieldSpec}. */
  static Optional<AllianceColor> allianceOf(final ArenaFieldSpec.HubFunnel funnel) {
    return switch (funnel.alliance().toUpperCase(Locale.ROOT)) {
      case "BLUE" -> Optional.of(AllianceColor.BLUE);
      case "RED" -> Optional.of(AllianceColor.RED);
      default -> Optional.empty();
    };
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
