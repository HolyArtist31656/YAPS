// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.SurfaceMaterial;

/**
 * A robot drives over balls on the carpet. Its rollers pull each ball up a ramp, and a flywheel
 * shoots it out at the back. Only contact with the spinning rollers moves the balls.
 */
final class FullRobotIntakeScenario implements TeaserScenario {

  private static final double MASS = 50.0;
  private static final double CENTER_HEIGHT = 0.16;
  private static final int BALLS = 3;
  private static final double FIRST_BALL_X = 1.6;
  private static final double BALL_DISTANCE = 1.0;
  private static final double DRIVE_SPEED = 1.3;
  private static final double DRIVE_ACCELERATION = 2.0;

  /** Slope of the ramp that the balls climb, and the place of its front edge in the robot. */
  private static final double SLOPE = Math.toRadians(40.0);

  private static final double LIP_X = 0.30;
  private static final double LIP_Z = 0.008;
  private static final double RAMP_LENGTH = 0.50;
  private static final double RAMP_HALF_THICKNESS = 0.004;

  /** Distances of the feed rollers and the flywheel from the front edge, along the ramp. */
  private static final double[] FEED_ROLLERS = {0.035, 0.135, 0.235, 0.335};

  private static final double FLYWHEEL = 0.450;
  private static final double FEED_RADIUS = 0.040;
  private static final double FLYWHEEL_RADIUS = 0.050;

  /** How much narrower than a ball the gaps under the rollers are. */
  private static final double SQUEEZE = 0.008;

  // Feed rollers have to be soft. Stiff ones press a ball into the corner between carpet and ramp.
  private static final double FEED_STIFFNESS_SCALE = 2.0;
  private static final double FLYWHEEL_STIFFNESS_SCALE = 9.0;
  private static final double FEED_SURFACE_SPEED = 4.0;
  private static final double FLYWHEEL_SURFACE_SPEED = 20.0;
  private static final int FRAMES = 300;

  @Override
  public String sceneId() {
    return "yaps_full_robot_intake";
  }

  @Override
  public double sampleHz() {
    return 60.0;
  }

  /** Returns X and Z in the robot of a point at a distance along the ramp and one above it. */
  private static double[] onRamp(final double along, final double above) {
    return new double[] {
      LIP_X - along * Math.cos(SLOPE) + above * Math.sin(SLOPE),
      LIP_Z + along * Math.sin(SLOPE) + above * Math.cos(SLOPE)
    };
  }

  private static String roller(
      final String name,
      final double along,
      final double radius,
      final double mass,
      final double stiffnessScale) {
    double[] center = onRamp(along, 2.0 * TeaserMjcf.BALL_RADIUS - SQUEEZE + radius);
    return String.format(
        Locale.ROOT,
        """
            <body name="%s" pos="%.5f 0 %.5f">
              <joint name="%s" type="hinge" axis="0 1 0" armature="0.0005"/>
              <geom type="cylinder" size="%.5f 0.085" euler="90 0 0" mass="%.3f" condim="3"
                  priority="3" material="roller" %s/>
              <geom type="box" size="%.5f 0.086 0.004" material="dark" %s/>
            </body>
        """,
        name,
        center[0],
        center[1],
        name,
        radius,
        mass,
        SurfaceMaterial.FOAM.withStiffnessScale(stiffnessScale).contactAttributes(),
        radius + 0.0005,
        TeaserMjcf.VISUAL);
  }

  @Override
  public String mjcf() {
    StringBuilder world = new StringBuilder();
    world.append(
        String.format(
            Locale.ROOT,
            """
            <body name="robot"><freejoint/>
            <inertial pos="0 0 %.3f" mass="%.3f" diaginertia="2.1 2.1 3.4"/>
            <camera name="chase" mode="trackcom" pos="0.2 -2.6 1.1" xyaxes="1 0 0 0 0.33 0.944"
                fovy="45"/>
            """,
            CENTER_HEIGHT,
            MASS));
    world.append(TeaserMjcf.wheels());
    String rail = "material=\"red\" " + TeaserMjcf.ROBOT_CONTACT;
    String guide = "material=\"clear\" " + TeaserMjcf.ROBOT_CONTACT;
    for (double side : new double[] {-1.0, 1.0}) {
      world.append(TeaserMjcf.box(0, side * 0.33, 0.14, 0.38, 0.05, 0.06, rail));
      world.append(
          TeaserMjcf.box(
              -0.02,
              side * 0.19,
              0.10,
              0.33,
              0.09,
              0.03,
              "material=\"frame\" " + TeaserMjcf.VISUAL));
      // Side plates of the ball path.
      world.append(TeaserMjcf.box(0.04, side * 0.092, 0.27, 0.36, 0.004, 0.25, guide));
    }
    double[] ramp = onRamp(0.5 * RAMP_LENGTH, -RAMP_HALF_THICKNESS);
    world.append(
        String.format(
            Locale.ROOT,
            "<geom name=\"ramp\" type=\"box\" pos=\"%.5f 0 %.5f\" size=\"%.5f 0.088 %.5f\""
                + " euler=\"0 %.3f 0\" condim=\"3\" material=\"frame\" %s/>\n",
            ramp[0],
            ramp[1],
            0.5 * RAMP_LENGTH,
            RAMP_HALF_THICKNESS,
            Math.toDegrees(SLOPE),
            FieldMaterialPreset.POLYCARBONATE.contactAttributes()));
    StringBuilder actuators = new StringBuilder("  <actuator>\n");
    for (int i = 0; i < FEED_ROLLERS.length; i++) {
      world.append(roller("feed_" + i, FEED_ROLLERS[i], FEED_RADIUS, 0.3, FEED_STIFFNESS_SCALE));
      actuators.append(
          String.format(
              Locale.ROOT,
              "    <velocity name=\"feed_%d\" joint=\"feed_%d\" kv=\"0.05\"/>\n",
              i,
              i));
    }
    world.append(roller("flywheel", FLYWHEEL, FLYWHEEL_RADIUS, 1.5, FLYWHEEL_STIFFNESS_SCALE));
    actuators.append("    <velocity name=\"flywheel\" joint=\"flywheel\" kv=\"0.05\"/>\n");
    world.append("</body>\n");
    for (int i = 0; i < BALLS; i++) {
      world.append(
          TeaserMjcf.ball(
              "ball_" + i, FIRST_BALL_X + i * BALL_DISTANCE, 0, TeaserMjcf.BALL_RADIUS));
    }
    return TeaserMjcf.document(
        sceneId(),
        "pos=\"1.2 -5.6 2.0\" xyaxes=\"1 0 0 0 0.30 0.954\" fovy=\"45\"",
        world.toString(),
        actuators.append("  </actuator>\n").toString());
  }

  @Override
  public List<TeaserFrame> simulate(final TeaserSimulation simulation) {
    int robot = simulation.body("robot");
    int flywheel = simulation.joint("flywheel");
    TractionDrive drive = new TractionDrive(simulation, robot, MASS, CENTER_HEIGHT);
    for (int i = 0; i < FEED_ROLLERS.length; i++) {
      // With positive spin the underside of a roller moves toward the back of the robot.
      simulation.command("feed_" + i, FEED_SURFACE_SPEED / FEED_RADIUS);
    }
    simulation.command("flywheel", FLYWHEEL_SURFACE_SPEED / FLYWHEEL_RADIUS);
    int captured = 0;
    int launched = 0;
    double launchSpeed = 0.0;
    double target = 0.0;
    for (int frame = 0; frame < FRAMES; frame++) {
      double[] chassis = simulation.state(robot).clone();
      String event = null;
      double climb = 0.0;
      // The balls go through in order, so only the next one of each kind can change.
      if (captured < BALLS) {
        double[] ball = simulation.state(simulation.body("ball_" + captured));
        if (alongRamp(chassis, ball) > FEED_ROLLERS[1]) {
          captured++;
          event = "intake_capture";
        }
      }
      if (launched < captured) {
        double[] ball = simulation.state(simulation.body("ball_" + launched));
        climb = ball[2] - TeaserMjcf.BALL_RADIUS;
        if (alongRamp(chassis, ball) > FLYWHEEL + 0.06) {
          if (event != null) {
            throw new IllegalStateException("Two events in frame " + frame);
          }
          launched++;
          event = "ball_launched";
          launchSpeed = Math.hypot(ball[7], ball[9]);
        }
      }
      Map<String, Double> metrics = new LinkedHashMap<>();
      metrics.put("chassis_speed_mps", Math.hypot(chassis[7], chassis[8]));
      metrics.put("balls_captured", (double) captured);
      metrics.put("balls_launched", (double) launched);
      // Height of the ball in the robot above the carpet, 0 without one.
      metrics.put("carried_ball_lift_m", climb);
      metrics.put("flywheel_speed_rad_per_s", simulation.bridge().jointVelocity(flywheel));
      // Stays 0 until the first launch.
      metrics.put("last_launch_speed_mps", launchSpeed);
      metrics.put("contacts", (double) simulation.bridge().activeContactCount());
      simulation.record(event, metrics);

      for (int step = 0; step < simulation.stepsPerFrame(); step++) {
        double dt = TeaserSimulation.STEP_SECONDS;
        double wanted = launched == BALLS ? 0.0 : DRIVE_SPEED;
        target =
            Math.clamp(wanted, target - DRIVE_ACCELERATION * dt, target + DRIVE_ACCELERATION * dt);
        drive.drive(target, 0.0);
        simulation.step();
      }
    }
    if (launched != BALLS) {
      throw new IllegalStateException("Only " + launched + " of " + BALLS + " balls were shot");
    }
    return simulation.finish();
  }

  /** Returns how far up the ramp a ball is, measured from the front edge. */
  private static double alongRamp(final double[] chassis, final double[] ball) {
    double[] ahead = TractionDrive.rotate(chassis, 1.0, 0.0, 0.0);
    double[] up = TractionDrive.rotate(chassis, 0.0, 0.0, 1.0);
    double deltaX = ball[0] - chassis[0];
    double deltaY = ball[1] - chassis[1];
    double deltaZ = ball[2] - chassis[2];
    double x = deltaX * ahead[0] + deltaY * ahead[1] + deltaZ * ahead[2];
    double z = deltaX * up[0] + deltaY * up[1] + deltaZ * up[2];
    return (LIP_X - x) * Math.cos(SLOPE) + (z - LIP_Z) * Math.sin(SLOPE);
  }
}
