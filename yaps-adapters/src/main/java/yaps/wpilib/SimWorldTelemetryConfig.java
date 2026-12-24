// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Seconds;

import java.util.Objects;
import java.util.Optional;
import org.jspecify.annotations.Nullable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.units.measure.Time;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.field.FieldOrigin;
import yaps.core.telemetry.TelemetryVerbosity;

/**
 * Settings for {@link SimWorldTelemetry}.
 *
 * <p>Most programs do not need this class. {@code SimWorldConfig.withTelemetry("YAPS",
 * TelemetryVerbosity.MID)} does the same for the default NetworkTables instance.
 */
public final class SimWorldTelemetryConfig {

  private String tableName = "YAPS";
  private TelemetryVerbosity verbosity = TelemetryVerbosity.MID;
  private FieldOrigin fieldOrigin = FieldOrigin.CENTER_RED;
  private Time gamePiecePeriod = Milliseconds.of(20.0);
  private boolean liveTuning;
  private @Nullable NetworkTableInstance networkTableInstance;

  /** Creates a config for the table {@code "YAPS"} at {@link TelemetryVerbosity#MID}. */
  public SimWorldTelemetryConfig() {}

  /**
   * Sets the table to publish under.
   *
   * @param name table name
   * @return this config
   */
  public SimWorldTelemetryConfig withTableName(final String name) {
    if (Objects.requireNonNull(name, "name must not be null").isBlank()) {
      throw new RobotSimConfigurationException(
          "SimWorldTelemetryConfig.withTableName(String)", "needs a name that is not blank");
    }
    this.tableName = name;
    return this;
  }

  /**
   * Sets how much to publish.
   *
   * @param telemetryVerbosity level
   * @return this config
   */
  public SimWorldTelemetryConfig withTelemetryVerbosity(
      final TelemetryVerbosity telemetryVerbosity) {
    this.verbosity = Objects.requireNonNull(telemetryVerbosity, "telemetryVerbosity");
    return this;
  }

  /**
   * Selects the origin of the published poses, which also decides the topic names. {@link
   * FieldOrigin#BLUE} publishes {@code RobotPoseBlueOrigin}, {@link FieldOrigin#CENTER_RED}
   * publishes {@code RobotPoseCenterRed}, and {@link FieldOrigin#CENTER} publishes {@code
   * RobotPose}.
   *
   * <p>This does not follow {@code SimWorldConfig.withFieldOrigin(...)}. Set both to the same
   * origin if you change one, or the topics and {@code SimWorld.getSimPose()} disagree.
   *
   * @param origin origin that matches your AdvantageScope field; the default is {@link
   *     FieldOrigin#CENTER_RED}
   * @return this config
   */
  public SimWorldTelemetryConfig withFieldOrigin(final FieldOrigin origin) {
    this.fieldOrigin = Objects.requireNonNull(origin, "origin must not be null");
    return this;
  }

  /**
   * Sets the shortest simulated time between two updates of the game piece poses.
   *
   * @param period period above zero
   * @return this config
   */
  public SimWorldTelemetryConfig withGamePiecePeriod(final Time period) {
    double seconds = Objects.requireNonNull(period, "period must not be null").in(Seconds);
    if (!Double.isFinite(seconds) || seconds <= 0.0) {
      throw new RobotSimConfigurationException(
          "SimWorldTelemetryConfig.withGamePiecePeriod(Time)",
          "needs a finite value above zero, but got " + seconds + " s");
    }
    this.gamePiecePeriod = period;
    return this;
  }

  /**
   * Chooses whether a dashboard may change the physics while the world runs. It only works at
   * {@link TelemetryVerbosity#HIGH}.
   *
   * <p>The values are under {@code /Tuning/}, followed by the table name: {@code
   * BrownoutVoltageVolts} and {@code CarpetFrictionScale}. {@code TunedRun} next to them turns
   * {@code true} with the first change and stays that way. A world with {@code
   * SimWorldConfig.withDeterminismLock(true)} refuses live tuning.
   *
   * @param enabled {@code true} to publish the values and read them back; the default is {@code
   *     false}
   * @return this config
   */
  public SimWorldTelemetryConfig withLiveTuning(final boolean enabled) {
    this.liveTuning = enabled;
    return this;
  }

  /**
   * Publishes to another NetworkTables instance than the default one, for example in a test.
   *
   * @param instance NetworkTables instance
   * @return this config
   */
  public SimWorldTelemetryConfig withNetworkTableInstance(final NetworkTableInstance instance) {
    this.networkTableInstance = Objects.requireNonNull(instance, "instance must not be null");
    return this;
  }

  /**
   * Returns the table to publish under.
   *
   * @return table name
   */
  public String getTableName() {
    return tableName;
  }

  /**
   * Returns how much is published.
   *
   * @return level
   */
  public TelemetryVerbosity getTelemetryVerbosity() {
    return verbosity;
  }

  /**
   * Returns the origin of the published poses.
   *
   * @return field origin
   */
  public FieldOrigin getFieldOrigin() {
    return fieldOrigin;
  }

  /**
   * Returns the shortest simulated time between two updates of the game piece poses.
   *
   * @return period
   */
  public Time getGamePiecePeriod() {
    return gamePiecePeriod;
  }

  /**
   * Returns whether live tuning was asked for.
   *
   * @return {@code true} if a dashboard may change the physics at {@link TelemetryVerbosity#HIGH}
   */
  public boolean isLiveTuning() {
    return liveTuning;
  }

  /**
   * Returns the NetworkTables instance.
   *
   * @return instance, or empty for the default one
   */
  public Optional<NetworkTableInstance> getNetworkTableInstance() {
    return Optional.ofNullable(networkTableInstance);
  }
}
