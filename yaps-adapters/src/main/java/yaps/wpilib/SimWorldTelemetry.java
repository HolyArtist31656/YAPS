// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Millimeters;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.lang.System.Logger;
import java.lang.System.Logger.Level;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.Function;
import java.util.function.LongSupplier;
import java.util.function.ObjDoubleConsumer;
import java.util.function.ToDoubleFunction;
import org.jspecify.annotations.Nullable;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.ConnectionInfo;
import org.wpilib.networktables.DoubleEntry;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.DoubleTopic;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.Publisher;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import yaps.core.field.FieldOrigin;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.YapsWorldSnapshot;
import yaps.core.telemetry.SimWorldTelemetrySink;
import yaps.core.telemetry.TelemetryVerbosity;

/**
 * Publishes a {@link SimWorld} to NetworkTables, for AdvantageScope.
 *
 * <p>{@code SimWorldConfig.withTelemetry(...)} creates one for you. Create it yourself and pass it
 * to {@code withTelemetrySink(...)} only if you need the options of {@link
 * SimWorldTelemetryConfig}.
 *
 * <p>Only the topics of the chosen {@link TelemetryVerbosity} exist. The names of pose topics end
 * in {@code BlueOrigin} with {@link FieldOrigin#BLUE} and in {@code CenterRed} with {@link
 * FieldOrigin#CENTER_RED}. With {@link FieldOrigin#CENTER}, they have no ending. {@code
 * RobotComponentPoses} never has one, because its poses are relative to the robot.
 *
 * <ul>
 *   <li>{@code LOW}: {@code RobotPose}, {@code BatteryVoltageVolts}
 *   <li>{@code MID} adds {@code RobotPoses}, {@code NpcRobotPoses}, {@code RobotComponentPoses},
 *       {@code GamePieces}, {@code Projectiles}, {@code SupplyCurrentAmps}, {@code BrownedOut}
 *   <li>{@code HIGH} adds {@code FlexingFieldPanels}, {@code MaxPerimeterFlexMm}, {@code
 *       MaxFunnelFlexDeg}, {@code ActiveContacts}, {@code MujocoNativeActive}, {@code
 *       PeakMotorTempCelsius}, {@code SimulationTimeSeconds}, {@code ImuAccel(X|Y|Z)MpsSq}, {@code
 *       ImuGyro(X|Y|Z)RadPerSec}
 * </ul>
 *
 * <p>Numbers with a unit carry it in the topic property {@code "unit"}, which AdvantageScope reads.
 *
 * <p>{@link SimWorldTelemetryConfig#withLiveTuning} adds values that a dashboard can change, under
 * {@code /Tuning/} and the table name. They are read in every {@link SimWorld#updateTelemetry()}. A
 * value that a dashboard still repeats from an earlier run is ignored. All other topics have the
 * property {@code "mutable"} set to {@code false}, so AdvantageScope 27 does not offer to edit
 * them.
 */
public final class SimWorldTelemetry implements SimWorldTelemetrySink {

  private static final Logger LOGGER = System.getLogger(SimWorldTelemetry.class.getName());

  private static final String ACCELERATION_UNIT = "meters_per_second_per_second";

  /** Simulated times are multiples of 1 ms, so this absorbs rounding only. */
  private static final double TIME_TOLERANCE_SECONDS = 1.0e-6;

  /**
   * A dashboard in tuning mode sends each typed value again after this time at the latest.
   * AdvantageScope does it every 0.25 s.
   */
  private static final double REPEAT_SECONDS = 1.0;

  /** Longest time that one loop adds to the clock, so that a paused program is not a silence. */
  private static final double MAX_LOOP_SECONDS = 0.1;

  private final FieldOrigin origin;
  private final String poseSuffix;
  private final NetworkTable table;
  private final List<Publisher> publishers = new ArrayList<>();
  private final StructPublisher<Pose3d> robotPose;
  private final DoublePublisher batteryVoltage;
  private final @Nullable MidTopics midTopics;
  private final @Nullable HighTopics highTopics;
  private final NetworkTableInstance networkTables;
  private final LongSupplier nanoTime;
  private final Function<NetworkTableInstance, Set<String>> connectionReader;
  private final @Nullable NetworkTable tuningTable;
  private @Nullable TuningTopics tuningTopics;

  /**
   * Creates the publishers for one world.
   *
   * @param config table, level and origin
   */
  public SimWorldTelemetry(final SimWorldTelemetryConfig config) {
    this(config, System::nanoTime);
  }

  /** Creates the publishers with a clock that a test can move. */
  SimWorldTelemetry(final SimWorldTelemetryConfig config, final LongSupplier nanoTime) {
    this(config, nanoTime, SimWorldTelemetry::connectionAddresses);
  }

  /** Also lets a test choose what happens while the connections are read. */
  SimWorldTelemetry(
      final SimWorldTelemetryConfig config,
      final LongSupplier nanoTime,
      final Function<NetworkTableInstance, Set<String>> connectionReader) {
    Objects.requireNonNull(config, "config must not be null");
    this.nanoTime = nanoTime;
    this.connectionReader = connectionReader;
    origin = config.getFieldOrigin();
    poseSuffix =
        switch (origin) {
          case BLUE -> "BlueOrigin";
          case CENTER -> "";
          case CENTER_RED -> "CenterRed";
        };
    networkTables = config.getNetworkTableInstance().orElseGet(NetworkTableInstance::getDefault);
    table = networkTables.getTable(config.getTableName());
    TelemetryVerbosity verbosity = config.getTelemetryVerbosity();
    robotPose = readOnly(table.getStructTopic("RobotPose" + poseSuffix, Pose3d.struct).publish());
    batteryVoltage = number("BatteryVoltageVolts", "volts");
    midTopics =
        verbosity.compareTo(TelemetryVerbosity.MID) >= 0
            ? new MidTopics(config.getGamePiecePeriod().in(Seconds))
            : null;
    highTopics = verbosity.compareTo(TelemetryVerbosity.HIGH) >= 0 ? new HighTopics() : null;
    tuningTable =
        config.isLiveTuning() && highTopics != null
            ? networkTables.getTable("Tuning" + withLeadingSlash(config.getTableName()))
            : null;
    if (config.isLiveTuning() && tuningTable == null) {
      LOGGER.log(
          Level.WARNING,
          "SimWorldTelemetryConfig.withLiveTuning(true) does nothing at TelemetryVerbosity."
              + verbosity
              + ". Use TelemetryVerbosity.HIGH.");
    }
  }

  /** Returns address and port of each connection. */
  private static Set<String> connectionAddresses(final NetworkTableInstance instance) {
    Set<String> addresses = new HashSet<>();
    for (ConnectionInfo connection : instance.getConnections()) {
      addresses.add(connection.remoteIp + ":" + connection.remotePort);
    }
    return addresses;
  }

  private static String withLeadingSlash(final String name) {
    return name.startsWith("/") ? name : "/" + name;
  }

  /** Topics that {@link TelemetryVerbosity#MID} adds. */
  private final class MidTopics {
    private final StructArrayPublisher<Pose3d> robotPoses = poses("RobotPoses");
    private final StructArrayPublisher<Pose3d> otherRobotPoses = poses("NpcRobotPoses");
    // Relative to the robot, so the name has no origin suffix.
    private final StructArrayPublisher<Pose3d> componentPoses =
        readOnly(table.getStructArrayTopic("RobotComponentPoses", Pose3d.struct).publish());
    private final StructArrayPublisher<Pose3d> gamePieces = poses("GamePieces");
    private final StructArrayPublisher<Pose3d> projectiles = poses("Projectiles");
    private final DoublePublisher supplyCurrent = number("SupplyCurrentAmps", "amps");
    private final BooleanPublisher brownedOut = flag("BrownedOut");
    private final double gamePiecePeriodSeconds;
    private double nextGamePieceSeconds = Double.NEGATIVE_INFINITY;

    private MidTopics(final double gamePiecePeriodSeconds) {
      this.gamePiecePeriodSeconds = gamePiecePeriodSeconds;
    }

    private void publish(final SimWorld world, final YapsWorldSnapshot snapshot) {
      List<Pose3d> robots = world.getRobotPoses(origin);
      robotPoses.set(toArray(robots));
      otherRobotPoses.set(toArray(robots.subList(1, robots.size())));
      componentPoses.set(toArray(world.getRobot(0).getComponentPoses()));
      projectiles.set(toArray(world.getProjectilePoses(origin)));
      supplyCurrent.set(snapshot.totalSupplyCurrentAmps());
      brownedOut.set(world.isBrownedOut());
      double now = snapshot.simulatedTimeSeconds();
      if (now >= nextGamePieceSeconds) {
        nextGamePieceSeconds = now + gamePiecePeriodSeconds - TIME_TOLERANCE_SECONDS;
        gamePieces.set(toArray(world.getGamePieces().getPoses(origin)));
      }
    }
  }

  /** Topics that {@link TelemetryVerbosity#HIGH} adds. */
  private final class HighTopics {
    private final StructArrayPublisher<Pose3d> fieldPanels = poses("FlexingFieldPanels");
    private final DoublePublisher perimeterFlex = number("MaxPerimeterFlexMm", "millimeters");
    private final DoublePublisher funnelFlex = number("MaxFunnelFlexDeg", "degrees");
    private final IntegerPublisher contacts =
        readOnly(table.getIntegerTopic("ActiveContacts").publish());
    private final BooleanPublisher nativeActive = flag("MujocoNativeActive");
    private final DoublePublisher motorTemperature = number("PeakMotorTempCelsius", "celsius");
    private final DoublePublisher simulationTime = number("SimulationTimeSeconds", "seconds");
    private final DoublePublisher accelX = number("ImuAccelXMpsSq", ACCELERATION_UNIT);
    private final DoublePublisher accelY = number("ImuAccelYMpsSq", ACCELERATION_UNIT);
    private final DoublePublisher accelZ = number("ImuAccelZMpsSq", ACCELERATION_UNIT);
    private final DoublePublisher gyroX = number("ImuGyroXRadPerSec", "radians_per_second");
    private final DoublePublisher gyroY = number("ImuGyroYRadPerSec", "radians_per_second");
    private final DoublePublisher gyroZ = number("ImuGyroZRadPerSec", "radians_per_second");

    private void publish(final SimWorld world, final YapsWorldSnapshot snapshot) {
      fieldPanels.set(toArray(world.getFieldPanelPoses(origin)));
      perimeterFlex.set(world.getMaxPerimeterFlex().in(Millimeters));
      funnelFlex.set(world.getMaxFunnelFlex().in(Degrees));
      contacts.set(snapshot.activeContactCount());
      nativeActive.set(snapshot.mujocoNativeActive());
      motorTemperature.set(snapshot.peakMotorWindingTempCelsius());
      simulationTime.set(snapshot.simulatedTimeSeconds());
      accelX.set(snapshot.imuSample().accelXMpsSq());
      accelY.set(snapshot.imuSample().accelYMpsSq());
      accelZ.set(snapshot.imuSample().accelZMpsSq());
      gyroX.set(snapshot.imuSample().gyroXRadPerSec());
      gyroY.set(snapshot.imuSample().gyroYRadPerSec());
      gyroZ.set(snapshot.imuSample().gyroZRadPerSec());
    }
  }

  /** Values under {@code /Tuning/} that a dashboard can change. */
  private final class TuningTopics {
    private final List<Tunable> tunables;
    private final BooleanPublisher tunedRun;

    /** Address and port of each connection in the previous loop. */
    private Set<String> connections = Set.of();

    private long lastNanos = nanoTime.getAsLong();
    private double nowSeconds;
    private double repeatsUntilSeconds = Double.NEGATIVE_INFINITY;

    private TuningTopics(final NetworkTable parent, final SimWorld world) {
      tunables =
          List.of(
              new Tunable(
                  parent.getDoubleTopic("BrownoutVoltageVolts"),
                  "volts",
                  running -> running.getBrownoutVoltage().in(Volts),
                  (running, volts) -> running.setBrownoutVoltage(Volts.of(volts)),
                  world),
              new Tunable(
                  parent.getDoubleTopic("CarpetFrictionScale"),
                  null,
                  SimWorld::getCarpetFrictionScale,
                  SimWorld::setCarpetFrictionScale,
                  world));
      tunedRun = readOnly(parent.getBooleanTopic("TunedRun").publish());
    }

    private void exchange(final SimWorld world) {
      advanceClock();
      // Read the values before the connections. The connection that sent a value is then listed, so
      // a value cannot slip in as an edit just before its dashboard is known.
      for (Tunable tunable : tunables) {
        tunable.read();
      }
      // To a new world, every connection is new.
      Set<String> current = connectionReader.apply(networkTables);
      if (!connections.containsAll(current)) {
        repeatsUntilSeconds = nowSeconds + REPEAT_SECONDS;
      }
      connections = current;
      for (Tunable tunable : tunables) {
        tunable.exchange(world, nowSeconds, nowSeconds < repeatsUntilSeconds);
      }
      tunedRun.set(world.isTunedRun());
    }

    private void advanceClock() {
      long nanos = nanoTime.getAsLong();
      nowSeconds += Math.min((nanos - lastNanos) * 1.0e-9, MAX_LOOP_SECONDS);
      lastNanos = nanos;
    }
  }

  /** One number that a dashboard can change. */
  private final class Tunable {
    private final DoubleEntry entry;
    private final ToDoubleFunction<SimWorld> getter;
    private final ObjDoubleConsumer<SimWorld> setter;

    /** Value that this class last wrote to or read from the topic. */
    private double lastSeen;

    /** Value of the topic in this loop. */
    private double requested;

    /** Value from an earlier run that a dashboard still repeated when it met this world. */
    private @Nullable Double leftover;

    private double leftoverSeenSeconds;

    /** Whether a dashboard has changed this world, which ends the search for a leftover. */
    private boolean edited;

    /** Value that the world refused last, so that its repeats are not logged. */
    private @Nullable Double refused;

    private Tunable(
        final DoubleTopic topic,
        final @Nullable String unit,
        final ToDoubleFunction<SimWorld> getter,
        final ObjDoubleConsumer<SimWorld> setter,
        final SimWorld world) {
      this.getter = getter;
      this.setter = setter;
      lastSeen = getter.applyAsDouble(world);
      entry = opened(topic.getEntry(lastSeen));
      // Every run starts from its config, even if an earlier run left a value on the topic.
      entry.set(lastSeen);
      if (unit != null) {
        setUnit(topic, unit);
      }
    }

    private void read() {
      requested = entry.get();
    }

    private void exchange(
        final SimWorld world, final double nowSeconds, final boolean newConnection) {
      if (requested != lastSeen && !isLeftover(requested, nowSeconds, newConnection)) {
        apply(world, requested);
      }
      // Shows the value in use after a refused one, and after robot code called the setter.
      lastSeen = getter.applyAsDouble(world);
      if (requested != lastSeen) {
        entry.set(lastSeen);
      }
    }

    private void apply(final SimWorld world, final double requested) {
      try {
        setter.accept(world, requested);
        edited = true;
        refused = null;
      } catch (IllegalArgumentException ex) {
        if (!Double.valueOf(requested).equals(refused)) {
          refused = requested;
          LOGGER.log(
              Level.WARNING, "Ignored " + entry.getTopic().getName() + ": " + ex.getMessage());
        }
      }
    }

    /**
     * Returns whether a value is a repeat from an earlier run instead of an edit.
     *
     * <p>Nobody types a value within {@link #REPEAT_SECONDS} of connecting, so a value that arrives
     * then is old. It stays old until its repeats stop, because the user cleared the box.
     */
    private boolean isLeftover(
        final double requested, final double nowSeconds, final boolean newConnection) {
      if (edited) {
        return false;
      }
      if (leftover == null) {
        if (!newConnection) {
          return false;
        }
        leftover = requested;
        LOGGER.log(
            Level.WARNING,
            "Ignored "
                + entry.getTopic().getName()
                + " = "
                + requested
                + " from an earlier run. To use it, clear the box in the dashboard for "
                + REPEAT_SECONDS
                + " s and type it again.");
      } else if (!leftover.equals(requested)
          || (!newConnection && nowSeconds - leftoverSeenSeconds > REPEAT_SECONDS)) {
        return false;
      }
      leftoverSeenSeconds = nowSeconds;
      return true;
    }
  }

  /** Returns whether a dashboard can change the world through this object. */
  @Override
  public boolean isLiveTuning() {
    return tuningTable != null;
  }

  @Override
  public void publish(final SimWorld world) {
    if (tuningTable != null) {
      if (tuningTopics == null) {
        tuningTopics = new TuningTopics(tuningTable, world);
      }
      tuningTopics.exchange(world);
    }
    YapsWorldSnapshot snapshot = world.getSnapshot();
    robotPose.set(world.getRobotPoses(origin).getFirst());
    batteryVoltage.set(snapshot.batteryVoltageVolts());
    if (midTopics != null) {
      midTopics.publish(world, snapshot);
    }
    if (highTopics != null) {
      highTopics.publish(world, snapshot);
    }
  }

  /** Removes the topics of this world from NetworkTables. */
  @Override
  public void close() {
    publishers.forEach(Publisher::close);
    publishers.clear();
  }

  private StructArrayPublisher<Pose3d> poses(final String name) {
    return readOnly(table.getStructArrayTopic(name + poseSuffix, Pose3d.struct).publish());
  }

  private DoublePublisher number(final String name, final String unit) {
    DoubleTopic topic = table.getDoubleTopic(name);
    DoublePublisher publisher = readOnly(topic.publish());
    setUnit(topic, unit);
    return publisher;
  }

  /**
   * Labels a topic for AdvantageScope.
   *
   * @param unit English unit name in snake case, as YAMS writes it
   */
  private static void setUnit(final DoubleTopic topic, final String unit) {
    // The value of a property is JSON, so a string needs quotes of its own.
    topic.setProperty("unit", "\"" + unit + "\"");
  }

  private BooleanPublisher flag(final String name) {
    return readOnly(table.getBooleanTopic(name).publish());
  }

  /** Tells a dashboard that a topic is a measurement. AdvantageScope 27 then has no edit box. */
  private <P extends Publisher> P readOnly(final P publisher) {
    publisher.getTopic().setProperty("mutable", "false");
    return opened(publisher);
  }

  private <P extends Publisher> P opened(final P publisher) {
    publishers.add(publisher);
    return publisher;
  }

  private static Pose3d[] toArray(final List<Pose3d> poses) {
    return poses.toArray(Pose3d[]::new);
  }
}
