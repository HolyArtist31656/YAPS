// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.util.ArrayList;
import java.util.List;
import java.util.OptionalLong;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.locks.LockSupport;
import java.util.function.BooleanSupplier;
import java.util.logging.Handler;
import java.util.logging.Level;
import java.util.logging.LogRecord;
import java.util.logging.Logger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTablesJNI;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.Topic;
import yaps.core.config.RobotSimConfig;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.telemetry.TelemetryVerbosity;

/**
 * Verifies {@link SimWorldTelemetry} against a dashboard that, like AdvantageScope, sends a typed
 * value again every 250 ms. The dashboard is a second NetworkTables instance on the network.
 */
final class SimWorldTelemetryTest {

  private static final String FRICTION = "CarpetFrictionScale";
  private static final long LOOP_NANOS = TimeUnit.MILLISECONDS.toNanos(20);
  private static final int LOOPS_PER_SECOND = 50;
  private static final int LOOPS_PER_REPEAT = 12;

  /** The client can correct its estimate of the server time while a value is on its way. */
  private static final long ESTIMATE_CHANGE_MICROS = 2_000;

  private final List<String> warnings = new ArrayList<>();
  private final Logger logger = Logger.getLogger(SimWorldTelemetry.class.getName());
  private final Handler handler =
      new Handler() {
        @Override
        public void publish(final LogRecord entry) {
          if (entry.getLevel().equals(Level.WARNING)) {
            warnings.add(entry.getMessage());
          }
        }

        @Override
        public void flush() {}

        @Override
        public void close() {}
      };

  private NetworkTableInstance server;
  private NetworkTable tuning;
  private long clockNanos;

  @BeforeEach
  void open() {
    server = NetworkTableInstance.create();
    tuning = server.getTable("Tuning/YAPS");
    logger.addHandler(handler);
    logger.setUseParentHandlers(false);
  }

  @AfterEach
  void close() {
    logger.setUseParentHandlers(true);
    logger.removeHandler(handler);
    server.close();
  }

  private SimWorld openWorld() {
    SimWorldTelemetryConfig config =
        new SimWorldTelemetryConfig()
            .withTelemetryVerbosity(TelemetryVerbosity.HIGH)
            .withLiveTuning(true)
            .withNetworkTableInstance(server);
    return new SimWorld(
        new SimWorldConfig(new RobotSimConfig())
            .withHeadless(true)
            .withTelemetrySink(new SimWorldTelemetry(config, () -> clockNanos)));
  }

  private void loop(final SimWorld world, final int count) {
    for (int i = 0; i < count; i++) {
      clockNanos += LOOP_NANOS;
      world.updateTelemetry();
    }
  }

  private double shown() {
    return tuning.getEntry(FRICTION).getDouble(Double.NaN);
  }

  private long lastChange() {
    return tuning.getEntry(FRICTION).getLastChange();
  }

  private boolean tunedRun() {
    return tuning.getEntry("TunedRun").getBoolean(false);
  }

  private static void await(final String what, final BooleanSupplier condition) {
    long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(10);
    while (!condition.getAsBoolean()) {
      assertTrue(System.nanoTime() < deadline, "timed out waiting for " + what);
      LockSupport.parkNanos(TimeUnit.MILLISECONDS.toNanos(1));
    }
  }

  private int startServer() throws IOException {
    int port;
    try (ServerSocket socket = new ServerSocket(0, 1, InetAddress.getLoopbackAddress())) {
      port = socket.getLocalPort();
    }
    server.startServer("", "127.0.0.1", "", port);
    return port;
  }

  /** A dashboard on the network whose tuning mode is on. */
  private final class Dashboard implements AutoCloseable {
    private final NetworkTableInstance client = NetworkTableInstance.create();
    private final DoublePublisher friction =
        client
            .getTable("Tuning/YAPS")
            .getDoubleTopic(FRICTION)
            .publish(PubSubOption.KEEP_DUPLICATES, PubSubOption.SEND_ALL);

    private Dashboard(final int port) {
      client.startClient("dashboard");
      client.setServer("127.0.0.1", port);
      await("the connection", () -> client.isConnected() && server.isConnected());
    }

    /** Sends a value and returns once the server has it, so the next loop reads it. */
    private void send(final double value) {
      // NetworkTables drops a value that is older than the last one, and the client only estimates
      // the time of the server. Both sides therefore wait until their next value is surely newer.
      await("a newer time in the dashboard", () -> earliestTimestamp() > lastChange());
      friction.set(value);
      client.flush();
      await("the value " + value, () -> shown() == value);
      await("a newer time in the robot", () -> NetworkTablesJNI.now() > lastChange());
    }

    /**
     * Returns the earliest time in microseconds that the server can see on a value sent now. Both
     * instances share one clock, so the offset is only the error of the estimate.
     */
    private long earliestTimestamp() {
      OptionalLong offset = client.getServerTimeOffset();
      return offset.isPresent()
          ? NetworkTablesJNI.now() - Math.abs(offset.getAsLong()) - ESTIMATE_CHANGE_MICROS
          : Long.MIN_VALUE;
    }

    /** Runs the world while the box in the dashboard keeps a value. */
    private void hold(final double value, final int repeats, final SimWorld world) {
      for (int i = 0; i < repeats; i++) {
        send(value);
        loop(world, LOOPS_PER_REPEAT);
      }
    }

    @Override
    public void close() {
      client.close();
      await("the disconnect", () -> !server.isConnected());
    }
  }

  // Values left over from an earlier run

  @Test
  void aNewWorldKeepsItsConfigWhileADashboardRepeatsAnOldValue() throws IOException {
    int port = startServer();
    try (Dashboard dashboard = new Dashboard(port)) {
      try (SimWorld world = openWorld()) {
        loop(world, 2 * LOOPS_PER_SECOND);
        dashboard.hold(0.3, 2, world);
        assertEquals(0.3, world.getCarpetFrictionScale());
        assertTrue(tunedRun());
      }
      assertEquals(List.of(), warnings);

      try (SimWorld world = openWorld()) {
        loop(world, 1);
        dashboard.hold(0.3, 20, world);
        assertEquals(1.0, world.getCarpetFrictionScale());
        assertEquals(1.0, shown());
        assertFalse(world.isTunedRun());
        assertFalse(tunedRun());
        assertEquals(1, warnings.size(), warnings::toString);
        assertTrue(warnings.getFirst().contains(FRICTION + " = 0.3"), warnings::toString);

        dashboard.hold(0.5, 1, world);
        assertEquals(0.5, world.getCarpetFrictionScale(), "an edit after the restart");
        assertTrue(tunedRun());
        dashboard.hold(0.3, 1, world);
        assertEquals(0.3, world.getCarpetFrictionScale(), "the old value, typed again");
      }
    }
  }

  @Test
  void aDashboardThatReconnectsLateDoesNotBringItsOldValueBack() throws IOException {
    int port = startServer();
    try (SimWorld world = openWorld()) {
      loop(world, 5 * LOOPS_PER_SECOND);
      for (int connection = 0; connection < 2; connection++) {
        try (Dashboard dashboard = new Dashboard(port)) {
          loop(world, 1);
          dashboard.hold(0.3, 6, world);
          assertEquals(1.0, world.getCarpetFrictionScale(), "connection " + connection);
          assertFalse(world.isTunedRun());
        }
        loop(world, 3 * LOOPS_PER_SECOND);
      }
      assertEquals(1, warnings.size(), warnings::toString);
    }
  }

  @Test
  void theOldValueCountsAsAnEditOnceItsRepeatsHaveStopped() throws IOException {
    int port = startServer();
    try (Dashboard dashboard = new Dashboard(port);
        SimWorld world = openWorld()) {
      loop(world, 1);
      dashboard.hold(0.3, 6, world);
      assertEquals(1.0, world.getCarpetFrictionScale());

      // The user clears the box, then types the same value.
      loop(world, 2 * LOOPS_PER_SECOND);
      dashboard.hold(0.3, 1, world);
      assertEquals(0.3, world.getCarpetFrictionScale());
    }
  }

  @Test
  void aPauseOfTheRobotLoopDoesNotTurnARepeatIntoAnEdit() throws IOException {
    int port = startServer();
    try (Dashboard dashboard = new Dashboard(port);
        SimWorld world = openWorld()) {
      loop(world, 1);
      clockNanos += TimeUnit.SECONDS.toNanos(10);
      dashboard.hold(0.3, 1, world);
      clockNanos += TimeUnit.SECONDS.toNanos(10);
      dashboard.hold(0.3, 1, world);
      assertEquals(1.0, world.getCarpetFrictionScale());
    }
  }

  @Test
  void theFirstEditOfASettledDashboardAppliesAtOnce() throws IOException {
    int port = startServer();
    try (Dashboard dashboard = new Dashboard(port);
        SimWorld world = openWorld()) {
      loop(world, 2 * LOOPS_PER_SECOND);
      dashboard.send(0.3);
      loop(world, 1);
      assertEquals(0.3, world.getCarpetFrictionScale());
      assertEquals(List.of(), warnings);
    }
  }

  @Test
  void aValueThatArrivesBeforeItsConnectionIsListedIsNotTakenAsAnEdit() {
    SimWorldTelemetryConfig config =
        new SimWorldTelemetryConfig()
            .withTelemetryVerbosity(TelemetryVerbosity.HIGH)
            .withLiveTuning(true)
            .withNetworkTableInstance(server);
    AtomicInteger reads = new AtomicInteger();
    try (DoublePublisher box = tuning.getDoubleTopic(FRICTION).publish()) {
      SimWorldTelemetry telemetry =
          new SimWorldTelemetry(
              config,
              () -> clockNanos,
              instance -> {
                // The dashboard connects and sends just after the first list was taken.
                if (reads.getAndIncrement() == 0) {
                  box.set(0.3);
                  return Set.of();
                }
                return Set.of("127.0.0.1:1234");
              });
      try (SimWorld world =
          new SimWorld(
              new SimWorldConfig(new RobotSimConfig())
                  .withHeadless(true)
                  .withTelemetrySink(telemetry))) {
        loop(world, LOOPS_PER_REPEAT);
        assertEquals(1.0, world.getCarpetFrictionScale());
        assertEquals(1.0, shown());
        assertFalse(world.isTunedRun());
        assertEquals(1, warnings.size(), warnings::toString);
      }
    }
  }

  // Refused values

  @Test
  void aRefusedValueIsLoggedOnceUntilAnotherOneArrives() {
    try (SimWorld world = openWorld();
        DoublePublisher box = tuning.getDoubleTopic(FRICTION).publish()) {
      loop(world, 1);
      for (double refused : new double[] {5.0, -1.0, Double.NaN}) {
        warnings.clear();
        for (int i = 0; i < 10; i++) {
          box.set(refused);
          loop(world, LOOPS_PER_REPEAT);
          assertEquals(1.0, shown());
        }
        assertEquals(1, warnings.size(), warnings::toString);
        assertTrue(warnings.getFirst().contains(FRICTION), warnings::toString);
      }
      assertFalse(world.isTunedRun());
    }
  }

  @Test
  void anAcceptedValueMakesTheSameRefusalWorthLoggingAgain() {
    try (SimWorld world = openWorld();
        DoublePublisher box = tuning.getDoubleTopic(FRICTION).publish()) {
      loop(world, 1);
      for (double value : new double[] {5.0, 5.0, 0.8, 5.0, 5.0}) {
        box.set(value);
        loop(world, 1);
      }
      assertEquals(0.8, world.getCarpetFrictionScale());
      assertEquals(2, warnings.size(), warnings::toString);
    }
  }

  // Metadata

  @Test
  void onlyTunableTopicsCanBeEditedInADashboard() {
    try (SimWorld world = openWorld()) {
      loop(world, 1);
      Set<String> editable = new TreeSet<>();
      for (Topic topic : server.getTopics()) {
        // NetworkTables itself describes the struct types under /.schema/.
        if (!topic.getName().startsWith("/.schema/")
            && !topic.getProperty("mutable").equals("false")) {
          editable.add(topic.getName());
        }
      }
      assertEquals(
          Set.of("/Tuning/YAPS/BrownoutVoltageVolts", "/Tuning/YAPS/" + FRICTION), editable);
      assertEquals(
          "\"volts\"",
          server.getTopic("/YAPS/BatteryVoltageVolts").getProperty("unit"),
          "the unit stays");
    }
  }
}
