// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import yaps.core.scene.FieldMaterialPreset;

/** A rack shoots twelve foam balls one after the other. They bounce, collide and roll to rest. */
final class BallPhysicsScenario implements TeaserScenario {

  private static final int BALLS = 12;
  private static final int COLUMNS = 4;
  private static final double SPACING = 0.18;
  private static final double SHELF_HEIGHT = 0.45;
  private static final double FIRST_SHOT_SECONDS = 0.5;
  private static final int FRAMES_BETWEEN_SHOTS = 9;
  private static final int FRAMES = 420;

  /** Slower impacts are left out of the restitution, because gravity distorts them. */
  private static final double MIN_IMPACT_MPS = 1.0;

  @Override
  public String sceneId() {
    return "yaps_ball_physics";
  }

  @Override
  public double sampleHz() {
    return 60.0;
  }

  @Override
  public String mjcf() {
    String wall = "material=\"clear\" " + FieldMaterialPreset.POLYCARBONATE.contactAttributes();
    String shelf = "material=\"frame\" " + FieldMaterialPreset.ALUMINUM.contactAttributes();
    StringBuilder world = new StringBuilder();
    world.append(TeaserMjcf.box(7.05, 0, 0.5, 0.05, 2.6, 0.5, wall));
    world.append(TeaserMjcf.box(-1.05, 0, 0.5, 0.05, 2.6, 0.5, wall));
    world.append(TeaserMjcf.box(3.0, 2.65, 0.5, 4.1, 0.05, 0.5, wall));
    world.append(TeaserMjcf.box(3.0, -2.65, 0.5, 4.1, 0.05, 0.5, wall));
    world.append(TeaserMjcf.box(0, 0, 0.5 * SHELF_HEIGHT, 0.30, 0.40, 0.5 * SHELF_HEIGHT, shelf));
    for (int i = 0; i < BALLS; i++) {
      world.append(
          TeaserMjcf.ball(
              "ball_" + i,
              SPACING * (1 - Math.floorDiv(i, COLUMNS)),
              SPACING * (i % COLUMNS - 1.5),
              SHELF_HEIGHT + TeaserMjcf.BALL_RADIUS));
    }
    return TeaserMjcf.document(
        sceneId(),
        "pos=\"3.0 -7.2 2.9\" xyaxes=\"1 0 0 0 0.32 0.95\" fovy=\"45\"",
        world.toString(),
        "");
  }

  @Override
  public List<TeaserFrame> simulate(final TeaserSimulation simulation) {
    int[] body = new int[BALLS];
    for (int i = 0; i < BALLS; i++) {
      body[i] = simulation.body("ball_" + i);
    }
    int firstShotFrame = Math.toIntExact(Math.round(FIRST_SHOT_SECONDS * sampleHz()));
    double[] fallSpeed = new double[BALLS];
    boolean[] squeezed = new boolean[BALLS];
    int launched = 0;
    int bounces = 0;
    double restitution = 0.0;
    for (int frame = 0; frame < FRAMES; frame++) {
      double highest = 0.0;
      double speedSum = 0.0;
      int airborne = 0;
      int rolling = 0;
      for (int i = 0; i < launched; i++) {
        double[] state = simulation.state(body[i]);
        double speed = Math.hypot(Math.hypot(state[7], state[8]), state[9]);
        highest = Math.max(highest, state[2]);
        speedSum += speed;
        if (state[2] > TeaserMjcf.BALL_RADIUS + 0.005) {
          airborne++;
        } else if (speed > 0.05) {
          rolling++;
        }
      }
      Map<String, Double> metrics = new LinkedHashMap<>();
      metrics.put("balls_launched", (double) launched);
      metrics.put("balls_airborne", (double) airborne);
      metrics.put("balls_rolling", (double) rolling);
      metrics.put("highest_ball_m", highest);
      metrics.put("mean_speed_mps", launched == 0 ? 0.0 : speedSum / launched);
      metrics.put("floor_bounces", (double) bounces);
      // Stays 0 until the first bounce. A ball that is hit during its bounce shows that here.
      metrics.put("last_bounce_restitution", restitution);
      metrics.put("contacts", (double) simulation.bridge().activeContactCount());

      int sinceFirst = frame - firstShotFrame;
      boolean shoot = launched < BALLS && sinceFirst >= 0 && sinceFirst % FRAMES_BETWEEN_SHOTS == 0;
      simulation.record(shoot ? "ball_launched" : null, metrics);
      if (shoot) {
        // Every shot crosses to the other side of the field, with a little backspin.
        double side = launched % COLUMNS - 1.5;
        simulation
            .bridge()
            .setBodyVelocity(
                body[launched], 3.1 + 0.12 * launched, -0.35 * side, 5.6, 0.0, -20.0, 0.0);
        launched++;
      }
      for (int step = 0; step < simulation.stepsPerFrame(); step++) {
        simulation.step();
        for (int i = 0; i < launched; i++) {
          double[] state = simulation.state(body[i]);
          if (state[2] <= TeaserMjcf.BALL_RADIUS) {
            squeezed[i] = true;
          } else if (squeezed[i]) {
            squeezed[i] = false;
            if (fallSpeed[i] > MIN_IMPACT_MPS) {
              bounces++;
              restitution = Math.max(0.0, state[9]) / fallSpeed[i];
            }
            fallSpeed[i] = 0.0;
          } else {
            fallSpeed[i] = -state[9];
          }
        }
      }
    }
    return simulation.finish();
  }
}
