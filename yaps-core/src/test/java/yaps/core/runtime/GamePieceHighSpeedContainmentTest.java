// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Locale;
import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;
import yaps.core.scene.ArenaFieldSpec;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/** Fires FUEL at walls, Hub funnel panels and Hub nets, and checks that nothing gets through. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class GamePieceHighSpeedContainmentTest {

  private static final double[] SPEEDS_MPS = {5.0, 8.0, 12.0, 15.0};
  private static final int SHOTS_PER_SPEED = 100;
  private static final double MAX_PERIMETER_FLEX_MM = 35.0;
  private static final double MAX_IMPACT_ANGLE_RAD = Math.toRadians(60.0);

  /** Body index of the first flexing panel: after one robot and one ball. */
  private static final int FIRST_PANEL = 2;

  private static final int WALL_COUNT = 4;

  /** Bodies of one Hub: six funnel panels, then the net. */
  private static final int BODIES_PER_HUB = 7;

  private static final ArenaFieldSpec FIELD = ArenaTestScenes.rebuiltField();

  /**
   * A flat panel, seen from the side the ball starts on.
   *
   * @param body body index
   * @param normal unit normal toward the shooter
   * @param across unit in-plane axis
   * @param up unit in-plane axis
   * @param halfAcross half extent along {@code across}
   * @param halfUp half extent along {@code up}
   * @param halfThickness half extent along {@code normal}
   */
  private record Panel(
      int body,
      AerodynamicVector normal,
      AerodynamicVector across,
      AerodynamicVector up,
      double halfAcross,
      double halfUp,
      double halfThickness) {}

  private static double dot(final AerodynamicVector left, final AerodynamicVector right) {
    return left.x() * right.x() + left.y() * right.y() + left.z() * right.z();
  }

  private static AerodynamicVector position(final RigidBodySnapshot body) {
    return new AerodynamicVector(
        body.positionXMeters(), body.positionYMeters(), body.positionZMeters());
  }

  private static List<Panel> walls() {
    AerodynamicVector up = new AerodynamicVector(0.0, 0.0, 1.0);
    AerodynamicVector alongX = new AerodynamicVector(1.0, 0.0, 0.0);
    AerodynamicVector alongY = new AerodynamicVector(0.0, 1.0, 0.0);
    double alliance = 0.5 * FIELD.perimeter().allianceWallHeightM();
    double side = 0.5 * FIELD.perimeter().sideWallHeightM();
    return List.of(
        new Panel(FIRST_PANEL, new AerodynamicVector(1, 0, 0), alongY, up, 4.035, alliance, 0.05),
        new Panel(
            FIRST_PANEL + 1, new AerodynamicVector(-1, 0, 0), alongY, up, 4.035, alliance, 0.05),
        new Panel(FIRST_PANEL + 2, new AerodynamicVector(0, 1, 0), alongX, up, 8.27, side, 0.05),
        new Panel(FIRST_PANEL + 3, new AerodynamicVector(0, -1, 0), alongX, up, 8.27, side, 0.05));
  }

  /** The inner faces of all twelve funnel panels, which is what a shot into a Hub hits. */
  private static List<Panel> funnelPanels() {
    Panel[] panels = new Panel[12];
    for (int hub = 0; hub < 2; hub++) {
      ArenaFieldSpec.HubFunnel f = FIELD.funnels().get(hub);
      double run = f.topRadiusM() - f.throatRadiusM();
      double rise = f.rimHeightM() - f.throatHeightM();
      double slant = Math.hypot(run, rise);
      double halfFace = 0.5 * (f.topRadiusM() + f.throatRadiusM()) / Math.sqrt(3.0);
      for (int k = 0; k < 6; k++) {
        double alpha = Math.toRadians(30.0 + 60.0 * k);
        double c = Math.cos(alpha);
        double s = Math.sin(alpha);
        panels[6 * hub + k] =
            new Panel(
                FIRST_PANEL + WALL_COUNT + BODIES_PER_HUB * hub + k,
                new AerodynamicVector(-c * rise / slant, -s * rise / slant, run / slant),
                new AerodynamicVector(-s, c, 0.0),
                new AerodynamicVector(c * run / slant, s * run / slant, rise / slant),
                halfFace,
                0.5 * slant,
                0.012);
      }
    }
    return List.of(panels);
  }

  private static List<Panel> nets() {
    AerodynamicVector across = new AerodynamicVector(0.0, 1.0, 0.0);
    AerodynamicVector up = new AerodynamicVector(0.0, 0.0, 1.0);
    int blueNet = FIRST_PANEL + WALL_COUNT + 6;
    return List.of(
        new Panel(blueNet, new AerodynamicVector(-1, 0, 0), across, up, 0.62, 0.52, 0.012),
        new Panel(
            blueNet + BODIES_PER_HUB,
            new AerodynamicVector(1, 0, 0),
            across,
            up,
            0.62,
            0.52,
            0.012));
  }

  /** Signed distance of the ball center from the panel's mid-plane, or NaN beside the panel. */
  private static double height(
      final Panel panel, final AerodynamicVector center, final AerodynamicVector ball) {
    AerodynamicVector d = ball.add(center.scale(-1.0));
    boolean beside =
        Math.abs(dot(d, panel.across())) > panel.halfAcross()
            || Math.abs(dot(d, panel.up())) > panel.halfUp();
    return beside ? Double.NaN : dot(d, panel.normal());
  }

  private static double uniform(final SplittableRandom random, final double limit) {
    return limit * (2.0 * random.nextDouble() - 1.0);
  }

  /** Fires every shot at the panels in turn and returns the peak wall deflection in mm. */
  private static double assertNothingEscapes(
      final String target, final List<Panel> panels, final double standoffMeters) {
    double touching = ArenaTestScenes.RADIUS;
    double peakFlexMeters = 0.0;
    SplittableRandom random = new SplittableRandom(2026L);
    String mjcf = ArenaTestScenes.mjcf(1, FIELD, GamePieceVariationSpec.none(), 0L);
    try (NativePhysicsBridge bridge = ArenaTestScenes.open(mjcf)) {
      bridge.step(ArenaTestScenes.STEP_SECONDS);
      AerodynamicVector[] rest = new AerodynamicVector[WALL_COUNT];
      for (int w = 0; w < WALL_COUNT; w++) {
        rest[w] = position(bridge.readBodySnapshot(FIRST_PANEL + w));
      }
      for (double speed : SPEEDS_MPS) {
        int hits = 0;
        int escapes = 0;
        for (int shot = 0; shot < SHOTS_PER_SPEED; shot++) {
          Panel panel = panels.get(shot % panels.size());
          AerodynamicVector center = position(bridge.readBodySnapshot(panel.body()));
          double angle = MAX_IMPACT_ANGLE_RAD * random.nextDouble();
          double heading = 2.0 * Math.PI * random.nextDouble();
          double a = uniform(random, Math.max(0.3 * panel.halfAcross(), panel.halfAcross() - 0.5));
          double u = uniform(random, 0.3 * panel.halfUp());
          AerodynamicVector inPlane =
              panel.across().scale(Math.cos(heading)).add(panel.up().scale(Math.sin(heading)));
          AerodynamicVector direction =
              panel.normal().scale(-Math.cos(angle)).add(inPlane.scale(Math.sin(angle)));
          AerodynamicVector start =
              center
                  .add(panel.across().scale(a))
                  .add(panel.up().scale(u))
                  .add(panel.normal().scale(panel.halfThickness() + touching + 0.002))
                  .add(direction.scale(-standoffMeters));
          AerodynamicVector velocity = direction.scale(speed);
          int ball = ArenaTestScenes.FIRST_BALL;
          double z = Math.max(start.z(), touching + 0.002);
          bridge.setBodyPose(ball, start.x(), start.y(), z, 1.0, 0.0, 0.0, 0.0, true);
          bridge.setBodyVelocity(ball, velocity.x(), velocity.y(), velocity.z(), 0.0, 0.0, 0.0);
          boolean hit = false;
          boolean escaped = false;
          for (int step = 0; step < 75; step++) {
            bridge.step(ArenaTestScenes.STEP_SECONDS);
            double height =
                height(
                    panel,
                    position(bridge.readBodySnapshot(panel.body())),
                    position(bridge.readBodySnapshot(ball)));
            hit |= height < panel.halfThickness() + touching;
            escaped |= height < 0.0;
            for (int w = 0; w < WALL_COUNT; w++) {
              AerodynamicVector now = position(bridge.readBodySnapshot(FIRST_PANEL + w));
              peakFlexMeters = Math.max(peakFlexMeters, now.add(rest[w].scale(-1.0)).magnitude());
            }
          }
          hits += hit ? 1 : 0;
          escapes += escaped ? 1 : 0;
          // Park the ball and let the panel come to rest.
          double[] shelf = ArenaMjcf.parkingPosition(0);
          bridge.setBodyPose(ball, shelf[0], shelf[1], shelf[2], 1.0, 0.0, 0.0, 0.0, true);
          bridge.step(0.2);
        }
        String context = String.format(Locale.ROOT, "%s at %.0f m/s", target, speed);
        assertTrue(hits >= 95, context + " must test the panel, hits: " + hits);
        assertEquals(0, escapes, context + ": balls that passed the mid-plane");
      }
    }
    return 1000.0 * peakFlexMeters;
  }

  @Test
  void perimeterWallsStopFuelWithinTheirFlexLimit() {
    double flexMm = assertNothingEscapes("wall", walls(), 0.30);
    assertTrue(flexMm > 0.1, "walls should flex under impact: " + flexMm);
    assertTrue(flexMm <= MAX_PERIMETER_FLEX_MM, "MaxPerimeterFlexMm: " + flexMm);
  }

  @Test
  void hubFunnelPanelsStopFuel() {
    double flexMm = assertNothingEscapes("funnel panel", funnelPanels(), 0.10);
    assertTrue(flexMm <= MAX_PERIMETER_FLEX_MM, "MaxPerimeterFlexMm: " + flexMm);
  }

  @Test
  void hubNetsStopFuel() {
    double flexMm = assertNothingEscapes("net", nets(), 0.30);
    assertTrue(flexMm <= MAX_PERIMETER_FLEX_MM, "MaxPerimeterFlexMm: " + flexMm);
  }

  @Test
  void robotRammingTheWallThroughFuelStaysWithinTheFlexLimit() {
    RobotSimulationConfig config = RobotSimulationConfig.builder().build();
    try (YapsWorld world =
        YapsWorld.createArena(
            config,
            NativeLibraryTestSupport.requireMujoco(),
            1,
            8,
            ArenaTestScenes.RADIUS,
            ArenaTestScenes.MASS,
            List.of(),
            FIELD)) {
      world.setRobotPose(2.5, 4.0, 0.16, 0.0, true);
      for (int i = 0; i < 8; i++) {
        world.setGamePiecePose(
            i, 0.3 + 0.2 * (i % 2), 3.7 + 0.16 * Math.floorDiv(i, 2), 0.08, true);
      }
      world.setHolonomicDriveTarget(-4.0, 0.0, 0.0);
      double peakMm = 0.0;
      boolean[] cleared = new boolean[8];
      for (int tick = 0; tick < 100; tick++) {
        world.stepRobotPeriod();
        peakMm = Math.max(peakMm, 1000.0 * world.maxPerimeterFlexMeters());
        for (int i = 0; i < 8; i++) {
          // Squeezed FUEL may pop up and over the wall, but it must never pass through it.
          TelemetryPose ball = world.gamePiecePoseBlueOrigin(i);
          boolean overTheTop = ball.zMeters() > FIELD.perimeter().allianceWallHeightM();
          cleared[i] |= overTheTop;
          assertTrue(cleared[i] || ball.xMeters() > 0.0, "FUEL " + i + " went through the wall");
        }
      }
      assertTrue(peakMm > 5.0, "robot must reach the wall: " + peakMm);
      assertTrue(peakMm <= MAX_PERIMETER_FLEX_MM, "MaxPerimeterFlexMm: " + peakMm);
      assertEquals(0, world.bufferFullWarnings());
    }
  }
}
