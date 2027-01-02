// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;
import yaps.core.nativebridge.NativeLibraryTestSupport;

/** Runs the showcase scenes in MuJoCo and reads their files back. */
final class TeaserScenariosTest {

  private static final Pattern LINE =
      Pattern.compile(
          "\\{\"frame\":(\\d+),\"t\":([^,]+),\"event\":(null|\"[a-z_]+\"),\"metrics\":\\{(.+)}}");

  @TempDir private Path folder;

  /** A captured scene as a renderer sees it. */
  private record Bundle(
      ByteBuffer states, int nq, int frames, List<String> events, List<String> metrics) {

    static Bundle read(final Path directory) throws IOException {
      ByteBuffer states =
          ByteBuffer.wrap(Files.readAllBytes(directory.resolve("states.bin")))
              .order(ByteOrder.LITTLE_ENDIAN);
      List<String> events = new ArrayList<>();
      List<String> metrics = new ArrayList<>();
      for (String text : Files.readAllLines(directory.resolve("telemetry.jsonl"))) {
        Matcher line = LINE.matcher(text);
        assertTrue(line.matches(), text);
        assertEquals(events.size(), Integer.parseInt(line.group(1)));
        assertEquals(
            states.getDouble(32 + events.size() * (8 + 8 * states.getInt(8))),
            Double.parseDouble(line.group(2)));
        events.add(line.group(3).replace("\"", ""));
        metrics.add(line.group(4));
      }
      return new Bundle(states, states.getInt(8), states.getInt(16), events, metrics);
    }

    double time(final int frame) {
      return states.getDouble(32 + frame * (8 + 8 * nq));
    }

    double qpos(final int frame, final int index) {
      return states.getDouble(32 + frame * (8 + 8 * nq) + 8 + 8 * index);
    }

    double metric(final int frame, final String name) {
      Matcher value = Pattern.compile("\"" + name + "\":([^,]+)").matcher(metrics.get(frame));
      assertTrue(value.find(), name);
      return Double.parseDouble(value.group(1));
    }

    List<String> markers() {
      return events.stream().filter(event -> !event.equals("null")).toList();
    }
  }

  private Bundle capture(final String sceneId) throws IOException {
    return Bundle.read(
        TeaserScenarios.capture(sceneId, NativeLibraryTestSupport.requireMujoco(), folder));
  }

  static List<String> sceneIds() {
    return TeaserScenarios.sceneIds();
  }

  @Test
  void thereAreFourScenes() {
    assertEquals(
        List.of(
            "yaps_climbing", "yaps_ball_physics", "yaps_robot_impacts", "yaps_full_robot_intake"),
        sceneIds());
  }

  @ParameterizedTest
  @MethodSource("sceneIds")
  void filesFollowTheFormat(final String sceneId) throws IOException {
    Bundle bundle = capture(sceneId);
    ByteBuffer states = bundle.states();
    assertEquals("YAPS", StandardCharsets.US_ASCII.decode(states.slice(0, 4)).toString());
    assertEquals(1, states.getInt(4), "version");
    Map<String, Integer> expectedNq =
        Map.of(
            "yaps_climbing",
            7 + 1,
            "yaps_ball_physics",
            12 * 7,
            "yaps_robot_impacts",
            2 * 7,
            "yaps_full_robot_intake",
            4 * 7 + 5);
    assertEquals(expectedNq.get(sceneId), bundle.nq());
    assertTrue(bundle.frames() > 0);
    assertEquals(32 + bundle.frames() * (8 + 8 * bundle.nq()), states.limit());
    assertEquals(bundle.frames(), bundle.events().size(), "one telemetry line per frame");
    double sampleHz = sceneId.equals("yaps_robot_impacts") ? 240.0 : 60.0;
    assertEquals(sampleHz, states.getDouble(20));
    assertEquals(0, states.getInt(28), "reserved");
    for (int frame = 0; frame < bundle.frames(); frame++) {
      assertEquals(frame / sampleHz, bundle.time(frame));
      assertTrue(frame == 0 || bundle.time(frame) > bundle.time(frame - 1));
    }
  }

  @ParameterizedTest
  @MethodSource("sceneIds")
  void theSceneFileIsTheOneThatRan(final String sceneId) throws IOException {
    Bundle bundle = capture(sceneId);
    String mjcf = Files.readString(folder.resolve(sceneId).resolve("scene.xml"));
    assertFalse(mjcf.isBlank());
    // It loads on its own, and starts where the recording does.
    try (TeaserSimulation simulation =
        new TeaserSimulation(NativeLibraryTestSupport.requireMujoco(), mjcf, 60.0)) {
      assertEquals(bundle.nq(), simulation.layout().nq());
      assertEquals(bundle.states().getInt(12), simulation.layout().nv());
      double[] start = simulation.layout().read(simulation.bridge());
      for (int i = 0; i < bundle.nq(); i++) {
        assertEquals(start[i], bundle.qpos(0, i), "qpos " + i);
      }
    }
  }

  @ParameterizedTest
  @MethodSource("sceneIds")
  void aSecondRunGivesTheSameBytes(final String sceneId) throws IOException {
    Path library = NativeLibraryTestSupport.requireMujoco();
    Path first = TeaserScenarios.capture(sceneId, library, folder.resolve("first"));
    Path second = TeaserScenarios.capture(sceneId, library, folder.resolve("second"));
    for (String file : List.of("scene.xml", "states.bin", "telemetry.jsonl")) {
      assertArrayEquals(
          Files.readAllBytes(first.resolve(file)), Files.readAllBytes(second.resolve(file)), file);
    }
  }

  @Test
  void theClimberHangsFromTheRungAfterItLatches() throws IOException {
    Bundle bundle = capture("yaps_climbing");
    assertEquals(List.of("climb_latch"), bundle.markers());
    int latch = bundle.events().indexOf("climb_latch");
    assertEquals(0.0, bundle.qpos(latch, 2), 0.005, "still on the carpet");
    for (int frame = bundle.frames() - 60; frame < bundle.frames(); frame++) {
      assertEquals(0.25, bundle.qpos(frame, 2), 0.02, "height of the chassis");
      // The winch carries the chassis and nothing else does.
      assertEquals(45.0 * 9.80665, bundle.metric(frame, "winch_pull_n"), 5.0);
    }
  }

  @Test
  void ballsBounceAndThenRollToRest() throws IOException {
    Bundle bundle = capture("yaps_ball_physics");
    assertEquals(12, bundle.markers().size());
    assertTrue(bundle.markers().stream().allMatch("ball_launched"::equals));
    int last = bundle.frames() - 1;
    assertTrue(bundle.metric(last, "floor_bounces") >= 12.0);
    assertTrue(
        bundle.events().indexOf("ball_launched") > 0, "the balls rest before the first shot");
    boolean rolled = false;
    for (int frame = 0; frame <= last; frame++) {
      double restitution = bundle.metric(frame, "last_bounce_restitution");
      double bounces = bundle.metric(frame, "floor_bounces");
      if (bounces >= 1.0 && bounces <= 20.0) {
        // SurfaceMaterial.FRC_CARPET documents about 0.65. Later, balls also hit each other while
        // they are on the carpet, and that changes single values.
        assertEquals(0.65, restitution, 0.05, "restitution in frame " + frame);
      }
      rolled |= bundle.metric(frame, "balls_rolling") >= 5.0;
    }
    assertTrue(rolled);
    assertTrue(bundle.metric(last, "mean_speed_mps") < 0.1);
    for (int ball = 0; ball < 12; ball++) {
      assertEquals(TeaserMjcf.BALL_RADIUS, bundle.qpos(last, 7 * ball + 2), 0.002);
    }
  }

  @Test
  void theImpactMarkerIsAtTheLargestImpulse() throws IOException {
    Bundle bundle = capture("yaps_robot_impacts");
    assertEquals(List.of("impact_peak"), bundle.markers());
    int peak = bundle.events().indexOf("impact_peak");
    double largest = bundle.metric(peak, "contact_impulse_ns");
    double total = 0.0;
    for (int frame = 0; frame < bundle.frames(); frame++) {
      assertTrue(bundle.metric(frame, "contact_impulse_ns") <= largest);
      // 84 cm wide bumpers, which give way by a few centimeters.
      assertTrue(bundle.metric(frame, "center_distance_m") > 0.75, "no tunneling");
      if (Math.abs(frame - peak) < 12) {
        total += bundle.metric(frame, "contact_impulse_ns");
      }
    }
    // Enough to stop a 56 kg robot that came at 3.5 m/s.
    assertTrue(total > 150.0 && total < 400.0, "impulse " + total);
    assertTrue(Math.abs(bundle.metric(peak + 10, "blue_yaw_rate_rad_per_s")) > 1.0);
  }

  @Test
  void rollersCarryEveryBallFromTheCarpetToTheFlywheel() throws IOException {
    Bundle bundle = capture("yaps_full_robot_intake");
    assertEquals(
        List.of(
            "intake_capture",
            "ball_launched",
            "intake_capture",
            "ball_launched",
            "intake_capture",
            "ball_launched"),
        bundle.markers());
    int captured = bundle.events().indexOf("intake_capture");
    int launched = bundle.events().indexOf("ball_launched");
    // The coordinates of a ball follow the 7 of the robot and the 5 of its rollers.
    int ballX = 7 + 5;
    int ballZ = ballX + 2;
    assertEquals(TeaserMjcf.BALL_RADIUS, bundle.qpos(0, ballZ), 1.0e-9, "on the carpet");
    assertTrue(bundle.qpos(launched, ballZ) > bundle.qpos(captured, ballZ) + 0.15);
    assertTrue(bundle.metric(launched, "last_launch_speed_mps") > 4.0);
    for (int frame = 1; frame < bundle.frames(); frame++) {
      double moved =
          Math.hypot(
              bundle.qpos(frame, ballX) - bundle.qpos(frame - 1, ballX),
              bundle.qpos(frame, ballZ) - bundle.qpos(frame - 1, ballZ));
      assertTrue(moved < 7.0 / 60.0, "a ball is never teleported, but moved " + moved + " m");
    }
  }

  @Test
  void readsNestedJointsInTheOrderOfMujoco() {
    String scene =
        """
        <mujoco><worldbody>
          <!-- <body name="ghost"><freejoint/></body> -->
          <body name="a" pos="1 2 3"><freejoint/><geom size="0.1"/>
            <body name="b"><joint name="slide" type="slide" ref="0.3"/><geom size="0.1"/></body>
            <body name='c'><joint type='hinge' name='hinge' ref="90"/><geom size="0.1"/></body>
          </body>
          <body name="d" pos="4 5 6" quat="0 1 0 0"><freejoint/><geom size="0.1"/></body>
        </worldbody></mujoco>
        """;
    try (TeaserSimulation simulation =
        new TeaserSimulation(NativeLibraryTestSupport.requireMujoco(), scene, 60.0)) {
      assertEquals(14, simulation.layout().nv());
      assertArrayEquals(
          new double[] {1, 2, 3, 1, 0, 0, 0, 0.3, 0.5 * Math.PI, 4, 5, 6, 0, 1, 0, 0},
          simulation.layout().read(simulation.bridge()),
          1.0e-12);
    }
  }

  @Test
  void refusesScenesWhoseCoordinatesItCannotOrder() {
    Path library = NativeLibraryTestSupport.requireMujoco();
    String scene =
        """
        <mujoco><worldbody><body name="b"><joint name="j" type="%s"/><geom size="0.1"/></body>
        </worldbody></mujoco>
        """;
    assertThrows(
        IllegalArgumentException.class,
        () -> new TeaserSimulation(library, scene.formatted("ball"), 60.0));
    try (TeaserSimulation simulation =
        new TeaserSimulation(library, scene.formatted("hinge"), 60.0)) {
      assertEquals(1, simulation.layout().nq());
    }
    assertThrows(
        IllegalArgumentException.class,
        () -> new TeaserSimulation(library, scene.formatted("hinge"), 50.0));
  }
}
