// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/** Two robots hit each other off center at full speed and spin apart. */
final class RobotImpactScenario implements TeaserScenario {

  private static final double MASS = 56.0;
  private static final double CENTER_HEIGHT = 0.20;
  private static final double BUMPER_HALF_WIDTH = 0.42;
  private static final double START_X = 2.6;
  private static final double OFFSET_Y = 0.16;
  private static final double TOP_SPEED = 3.5;
  private static final double RED_TOP_SPEED = 2.8;

  /** How long both drivers keep pushing after the hit, before they brake. */
  private static final double PUSH_SECONDS = 0.6;

  private static final double ACCELERATION = 5.0;
  private static final int FRAMES = 600;

  @Override
  public String sceneId() {
    return "yaps_robot_impacts";
  }

  @Override
  public double sampleHz() {
    return 240.0;
  }

  @Override
  public String mjcf() {
    return TeaserMjcf.document(
        sceneId(),
        "pos=\"0 -4.2 2.0\" xyaxes=\"1 0 0 0 0.38 0.925\" fovy=\"45\"",
        robot("blue", -START_X, OFFSET_Y, 0) + robot("red", START_X, -OFFSET_Y, 180),
        "");
  }

  private static String robot(
      final String name, final double x, final double y, final int yawDegrees) {
    // Inertia of a uniform box of the size of the bumpers and 0.3 m height.
    double side = 4.0 * BUMPER_HALF_WIDTH * BUMPER_HALF_WIDTH;
    double roll = MASS * (side + 0.09) / 12.0;
    double yaw = MASS * side / 6.0;
    return String.format(
            Locale.ROOT,
            """
            <body name="%s" pos="%.5f %.5f 0" euler="0 0 %d"><freejoint/>
            <inertial pos="0 0 %.3f" mass="%.3f" diaginertia="%.5f %.5f %.5f"/>
            """,
            name,
            x,
            y,
            yawDegrees,
            CENTER_HEIGHT,
            MASS,
            roll,
            roll,
            yaw)
        + TeaserMjcf.wheels()
        + TeaserMjcf.box(
            0,
            0,
            0.18,
            BUMPER_HALF_WIDTH,
            BUMPER_HALF_WIDTH,
            0.0625,
            "material=\"" + name + "\" " + TeaserMjcf.ROBOT_CONTACT)
        + TeaserMjcf.box(0, 0, 0.18, 0.34, 0.34, 0.07, "material=\"dark\" " + TeaserMjcf.VISUAL)
        + TeaserMjcf.box(
            -0.05, 0.2, 0.45, 0.02, 0.02, 0.2, "material=\"frame\" " + TeaserMjcf.VISUAL)
        + TeaserMjcf.box(
            -0.05, -0.2, 0.45, 0.02, 0.02, 0.2, "material=\"frame\" " + TeaserMjcf.VISUAL)
        + TeaserMjcf.box(
            -0.05, 0, 0.67, 0.02, 0.22, 0.02, "material=\"frame\" " + TeaserMjcf.VISUAL)
        + TeaserMjcf.box(0.2, 0, 0.29, 0.08, 0.22, 0.04, "material=\"frame\" " + TeaserMjcf.VISUAL)
        + "</body>\n";
  }

  @Override
  public List<TeaserFrame> simulate(final TeaserSimulation simulation) {
    int blue = simulation.body("blue");
    int red = simulation.body("red");
    TractionDrive blueDrive = new TractionDrive(simulation, blue, MASS, CENTER_HEIGHT);
    TractionDrive redDrive = new TractionDrive(simulation, red, MASS, CENTER_HEIGHT);
    double target = 0.0;
    double sinceHit = -1.0;
    double strongest = 0.0;
    int strongestFrame = -1;
    double impulse = 0.0;
    for (int frame = 0; frame < FRAMES; frame++) {
      if (impulse > strongest) {
        strongest = impulse;
        strongestFrame = frame;
      }
      double[] state = simulation.state(blue).clone();
      double[] other = simulation.state(red);
      double deltaX = other[0] - state[0];
      double deltaY = other[1] - state[1];
      double distance = Math.hypot(deltaX, deltaY);
      Map<String, Double> metrics = new LinkedHashMap<>();
      // What the other robot did to the blue one since the last frame.
      metrics.put("contact_impulse_ns", impulse);
      metrics.put("mean_contact_force_n", impulse * sampleHz());
      metrics.put("center_distance_m", distance);
      metrics.put(
          "closing_speed_mps",
          ((state[7] - other[7]) * deltaX + (state[8] - other[8]) * deltaY) / distance);
      metrics.put("blue_speed_mps", Math.hypot(state[7], state[8]));
      metrics.put("red_speed_mps", Math.hypot(other[7], other[8]));
      metrics.put("blue_yaw_rate_rad_per_s", state[12]);
      metrics.put("red_yaw_rate_rad_per_s", other[12]);
      metrics.put("contacts", (double) simulation.bridge().activeContactCount());
      simulation.record(null, metrics);

      double impulseX = 0.0;
      double impulseY = 0.0;
      for (int step = 0; step < simulation.stepsPerFrame(); step++) {
        boolean braking = sinceHit > PUSH_SECONDS;
        target = Math.min(TOP_SPEED, target + ACCELERATION * TeaserSimulation.STEP_SECONDS);
        blueDrive.drive(braking ? 0.0 : target, 0.0);
        redDrive.drive(braking ? 0.0 : -Math.min(RED_TOP_SPEED, target), 0.0);
        double[] before = centerVelocity(simulation.state(blue));
        simulation.step();
        double[] after = centerVelocity(simulation.state(blue));
        // The carpet only pushes up, so what the tires do not explain is the collision.
        double stepX =
            MASS * (after[0] - before[0]) - blueDrive.forceX() * TeaserSimulation.STEP_SECONDS;
        double stepY =
            MASS * (after[1] - before[1]) - blueDrive.forceY() * TeaserSimulation.STEP_SECONDS;
        impulseX += stepX;
        impulseY += stepY;
        if (sinceHit >= 0.0 || Math.hypot(stepX, stepY) > 1.0) {
          sinceHit = Math.max(0.0, sinceHit) + TeaserSimulation.STEP_SECONDS;
        }
      }
      impulse = Math.hypot(impulseX, impulseY);
    }
    if (strongestFrame < 0 || sinceHit < 0.0) {
      throw new IllegalStateException("The robots missed each other");
    }
    simulation.mark(strongestFrame, "impact_peak");
    return simulation.finish();
  }

  /** Returns the horizontal velocity of the center of mass. */
  private static double[] centerVelocity(final double[] state) {
    double[] center = TractionDrive.rotate(state, 0.0, 0.0, CENTER_HEIGHT);
    return new double[] {
      state[7] + state[11] * center[2] - state[12] * center[1],
      state[8] + state[12] * center[0] - state[10] * center[2]
    };
  }
}
