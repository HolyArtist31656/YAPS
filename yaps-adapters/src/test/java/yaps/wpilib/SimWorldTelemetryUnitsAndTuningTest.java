// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Volts;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.Topic;
import yaps.core.config.RobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.runtime.SimWorld;
import yaps.core.runtime.SimWorldConfig;
import yaps.core.scene.RobotModel;
import yaps.core.telemetry.TelemetryVerbosity;

/** Verifies the unit labels of {@link SimWorldTelemetry} and its live tuning. */
final class SimWorldTelemetryUnitsAndTuningTest {

  /** Unit names as AdvantageScope and YAMS spell them, in the JSON that NetworkTables stores. */
  private static final Map<String, String> UNITS =
      Map.ofEntries(
          Map.entry("BatteryVoltageVolts", "\"volts\""),
          Map.entry("SupplyCurrentAmps", "\"amps\""),
          Map.entry("MaxPerimeterFlexMm", "\"millimeters\""),
          Map.entry("MaxFunnelFlexDeg", "\"degrees\""),
          Map.entry("PeakMotorTempCelsius", "\"celsius\""),
          Map.entry("SimulationTimeSeconds", "\"seconds\""),
          Map.entry("ImuAccelXMpsSq", "\"meters_per_second_per_second\""),
          Map.entry("ImuAccelYMpsSq", "\"meters_per_second_per_second\""),
          Map.entry("ImuAccelZMpsSq", "\"meters_per_second_per_second\""),
          Map.entry("ImuGyroXRadPerSec", "\"radians_per_second\""),
          Map.entry("ImuGyroYRadPerSec", "\"radians_per_second\""),
          Map.entry("ImuGyroZRadPerSec", "\"radians_per_second\""));

  private static final Set<String> TUNING_TOPICS =
      Set.of("BrownoutVoltageVolts", "CarpetFrictionScale", "TunedRun");

  private NetworkTableInstance networkTables;
  private NetworkTable tuning;

  @BeforeEach
  void openNetworkTables() {
    networkTables = NetworkTableInstance.create();
    tuning = networkTables.getTable("Tuning").getSubTable("YAPS");
  }

  @AfterEach
  void closeNetworkTables() {
    networkTables.close();
  }

  private SimWorldTelemetryConfig telemetry(final TelemetryVerbosity verbosity) {
    return new SimWorldTelemetryConfig()
        .withTelemetryVerbosity(verbosity)
        .withNetworkTableInstance(networkTables);
  }

  private SimWorldTelemetryConfig liveTuning() {
    return telemetry(TelemetryVerbosity.HIGH).withLiveTuning(true);
  }

  private static SimWorldConfig headless(final SimWorldTelemetryConfig telemetry) {
    return new SimWorldConfig(new RobotSimConfig())
        .withHeadless(true)
        .withTelemetrySink(new SimWorldTelemetry(telemetry));
  }

  private Set<String> topicsBelow(final String prefix) {
    return Arrays.stream(networkTables.getTopics(prefix))
        .filter(Topic::exists)
        .map(topic -> topic.getName().substring(prefix.length()))
        .collect(Collectors.toSet());
  }

  private double shown(final String name) {
    return tuning.getEntry(name).getDouble(Double.NaN);
  }

  private boolean tunedRun() {
    return tuning.getEntry("TunedRun").getBoolean(false);
  }

  // Units

  @Test
  void everyNumberCarriesItsUnit() {
    try (SimWorld world = new SimWorld(headless(telemetry(TelemetryVerbosity.HIGH)))) {
      world.simIterate();
      world.updateTelemetry();
      Map<String, String> published = new TreeMap<>();
      for (Topic topic : networkTables.getTopics("/YAPS/")) {
        if (topic.getTypeString().equals("double")) {
          published.put(topic.getName().substring("/YAPS/".length()), topic.getProperty("unit"));
        }
      }
      assertEquals(new TreeMap<>(UNITS), published);
    }
  }

  @Test
  void lowerLevelsCarryUnitsToo() {
    try (SimWorld world = new SimWorld(headless(telemetry(TelemetryVerbosity.MID)))) {
      world.updateTelemetry();
      NetworkTable table = networkTables.getTable("YAPS");
      assertEquals("\"volts\"", table.getTopic("BatteryVoltageVolts").getProperty("unit"));
      assertEquals("\"amps\"", table.getTopic("SupplyCurrentAmps").getProperty("unit"));
    }
  }

  @Test
  void simulationTimeFollowsTheWorld() {
    try (SimWorld world = new SimWorld(headless(telemetry(TelemetryVerbosity.HIGH)))) {
      for (int i = 0; i < 25; i++) {
        world.simIterate();
      }
      world.updateTelemetry();
      double seconds =
          networkTables.getTable("YAPS").getEntry("SimulationTimeSeconds").getDouble(Double.NaN);
      assertEquals(0.5, seconds, 1.0e-9);
    }
  }

  // Live tuning

  @Test
  void liveTuningIsOffUnlessAskedForAtHigh() {
    assertFalse(new SimWorldTelemetryConfig().isLiveTuning());
    for (TelemetryVerbosity verbosity : TelemetryVerbosity.values()) {
      for (boolean enabled : new boolean[] {false, true}) {
        SimWorldTelemetryConfig config = telemetry(verbosity).withLiveTuning(enabled);
        assertEquals(enabled, config.isLiveTuning());
        boolean expected = enabled && verbosity == TelemetryVerbosity.HIGH;
        try (SimWorldTelemetry sink = new SimWorldTelemetry(config)) {
          assertEquals(expected, sink.isLiveTuning());
        }
        try (SimWorld world = new SimWorld(headless(config))) {
          world.updateTelemetry();
          assertEquals(
              expected ? TUNING_TOPICS : Set.of(), topicsBelow("/Tuning/YAPS/"), verbosity + "");
        }
        assertEquals(Set.of(), topicsBelow("/Tuning/"), "after closing");
      }
    }
  }

  @Test
  void withoutLiveTuningADashboardChangesNothing() {
    try (DoublePublisher dashboard = tuning.getDoubleTopic("CarpetFrictionScale").publish();
        SimWorld world = new SimWorld(headless(telemetry(TelemetryVerbosity.HIGH)))) {
      dashboard.set(0.5);
      world.updateTelemetry();
      assertEquals(1.0, world.getCarpetFrictionScale());
      assertFalse(world.isTunedRun());
    }
  }

  @Test
  void theTopicsStartWithTheConfiguredValuesAndUnits() {
    SimWorldConfig config =
        new SimWorldConfig(new RobotSimConfig().withBrownoutVoltage(Volts.of(6.75)))
            .withHeadless(true)
            .withTelemetrySink(new SimWorldTelemetry(liveTuning()));
    // A value left over from an earlier run.
    try (DoublePublisher dashboard = tuning.getDoubleTopic("BrownoutVoltageVolts").publish()) {
      dashboard.set(9.0);
      try (SimWorld world = new SimWorld(config)) {
        world.updateTelemetry();
        world.updateTelemetry();
        assertEquals(6.75, shown("BrownoutVoltageVolts"));
        assertEquals(6.75, world.getBrownoutVoltage().in(Volts));
        assertEquals(1.0, shown("CarpetFrictionScale"));
        assertFalse(tunedRun());
        assertEquals("\"volts\"", tuning.getTopic("BrownoutVoltageVolts").getProperty("unit"));
        assertEquals("null", tuning.getTopic("CarpetFrictionScale").getProperty("unit"));
      }
    }
  }

  @Test
  void aDashboardChangesTheWorldAndTunedRunLatches() {
    try (SimWorld world = new SimWorld(headless(liveTuning()));
        DoublePublisher friction = tuning.getDoubleTopic("CarpetFrictionScale").publish();
        DoublePublisher brownout = tuning.getDoubleTopic("BrownoutVoltageVolts").publish()) {
      world.updateTelemetry();
      double configuredVolts = shown("BrownoutVoltageVolts");
      assertFalse(tunedRun());

      friction.set(0.6);
      assertEquals(1.0, world.getCarpetFrictionScale(), "applied by updateTelemetry() only");
      world.updateTelemetry();
      assertEquals(0.6, world.getCarpetFrictionScale());
      assertTrue(tunedRun());

      friction.set(1.0);
      brownout.set(13.5);
      world.updateTelemetry();
      assertEquals(1.0, world.getCarpetFrictionScale());
      assertEquals(13.5, world.getBrownoutVoltage().in(Volts));
      assertTrue(networkTables.getTable("YAPS").getEntry("BrownedOut").getBoolean(false));

      brownout.set(configuredVolts);
      world.updateTelemetry();
      assertEquals(configuredVolts, world.getBrownoutVoltage().in(Volts));
      assertTrue(tunedRun(), "stays true after both values are back");

      // Nobody can clear the flag from a dashboard.
      tuning.getEntry("TunedRun").setBoolean(false);
      world.updateTelemetry();
      assertTrue(tunedRun());
    }
  }

  @Test
  void refusedValuesAreReplacedByTheValueInUse() {
    try (SimWorld world = new SimWorld(headless(liveTuning()));
        DoublePublisher friction = tuning.getDoubleTopic("CarpetFrictionScale").publish()) {
      world.updateTelemetry();
      for (double impossible : new double[] {-1.0, 50.0, Double.NaN}) {
        friction.set(impossible);
        world.updateTelemetry();
        assertEquals(1.0, world.getCarpetFrictionScale());
        assertEquals(1.0, shown("CarpetFrictionScale"));
        assertFalse(tunedRun());
      }
      friction.set(0.8);
      world.updateTelemetry();
      assertEquals(0.8, world.getCarpetFrictionScale());
    }
  }

  @Test
  void aChangeFromRobotCodeShowsUpAndIsNotOverwritten() {
    try (SimWorld world = new SimWorld(headless(liveTuning()))) {
      world.updateTelemetry();
      world.setBrownoutVoltage(Volts.of(8.0));
      world.updateTelemetry();
      world.updateTelemetry();
      assertEquals(8.0, world.getBrownoutVoltage().in(Volts));
      assertEquals(8.0, shown("BrownoutVoltageVolts"));
      assertTrue(tunedRun());
    }
  }

  @Test
  void eachTableHasItsOwnTuning() {
    try (SimWorld world = new SimWorld(headless(liveTuning().withTableName("/Practice")))) {
      world.updateTelemetry();
      assertEquals(TUNING_TOPICS, topicsBelow("/Tuning/Practice/"));
      assertEquals(Set.of(), topicsBelow("/Tuning/YAPS/"));
    }
  }

  @Test
  void theDeterminismLockRefusesLiveTuning() {
    SimWorldConfig locked = headless(liveTuning()).withDeterminismLock(true);
    String message =
        String.valueOf(
            assertThrows(RobotSimConfigurationException.class, () -> new SimWorld(locked))
                .getMessage());
    assertTrue(message.contains("withDeterminismLock"), message);
    assertTrue(message.contains("withLiveTuning(true)"), message);
    assertEquals(Set.of(), topicsBelow("/Tuning/"));

    try (SimWorld world =
        new SimWorld(headless(telemetry(TelemetryVerbosity.HIGH)).withDeterminismLock(true))) {
      world.updateTelemetry();
      assertEquals(Set.of(), topicsBelow("/Tuning/"));
    }
  }

  // Custom robots

  @Test
  void aCustomRobotPublishesItsPartsNextToGamePieces() {
    Path library = Path.of(System.getProperty("yaps.native.library", "missing"));
    Assumptions.assumeTrue(Files.isRegularFile(library), "needs MuJoCo");
    RobotModel model =
        RobotModel.fromMjcfString(
            """
            <mujoco><worldbody><body name="robot"><freejoint/>
              <geom type="box" size="0.35 0.35 0.05" pos="0 0 0.12" mass="45"/>
              <body name="lift" pos="0 0 0.3">
                <joint name="j_lift" type="slide" axis="0 0 1" range="0 1"/>
                <geom type="box" size="0.1 0.1 0.05" mass="5" contype="0"/>
              </body>
            </body></worldbody>
            <contact><exclude body1="robot" body2="lift"/></contact>
            <actuator><position name="lift" joint="j_lift" kp="12000" kv="600"/></actuator>
            </mujoco>
            """,
            null,
            "robot");
    SimWorldConfig config =
        new SimWorldConfig(new RobotSimConfig().withRobotModel(model))
            .withGamePieceCount(2)
            .withTelemetrySink(new SimWorldTelemetry(telemetry(TelemetryVerbosity.MID)));
    try (SimWorld world = new SimWorld(config)) {
      world.getGamePieces().place(1, new Translation3d(2.27, 2.105, 0.075));
      world.getRobot(0).setMotorCommand("lift", 0.5);
      for (int i = 0; i < 75; i++) {
        world.simIterate();
      }
      world.updateTelemetry();
      Pose3d[] parts = poses("RobotComponentPoses");
      Pose3d[] pieces = poses("GamePiecesCenterRed");
      assertEquals(1, parts.length);
      assertEquals(0.3 + world.getRobot(0).getJointPosition("j_lift"), parts[0].getZ(), 1.0e-6);
      assertEquals(1, pieces.length);
      assertEquals(2.27, pieces[0].getX(), 0.01);
      assertEquals(2.105, pieces[0].getY(), 0.01);
    }
  }

  private Pose3d[] poses(final String name) {
    try (var subscriber =
        networkTables
            .getTable("YAPS")
            .getStructArrayTopic(name, Pose3d.struct)
            .subscribe(new Pose3d[0])) {
      return subscriber.get();
    }
  }
}
