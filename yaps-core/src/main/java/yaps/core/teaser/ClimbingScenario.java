// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import yaps.core.scene.FieldMaterialPreset;

/** A robot raises its hook, backs under a steel rung, latches on and pulls itself up. */
final class ClimbingScenario implements TeaserScenario {

  private static final double INCH = 0.0254;
  private static final double RUNG_RADIUS = 0.83 * INCH;
  private static final double CHASSIS_MASS = 45.0;
  private static final double MAST_MASS = 2.0;
  private static final double CENTER_HEIGHT = 0.12;
  private static final double START_X = 1.5;
  private static final double MAST_RAISED = 0.33;
  private static final double RAISE_SPEED = 0.5;
  private static final double CLIMB_SPEED = 0.15;
  private static final double WINCH_STIFFNESS = 60000.0;
  private static final double WINCH_DAMPING = 3000.0;
  private static final int FRAMES = 480;

  @Override
  public String sceneId() {
    return "yaps_climbing";
  }

  @Override
  public double sampleHz() {
    return 60.0;
  }

  @Override
  public String mjcf() {
    String steel = "material=\"steel\" " + FieldMaterialPreset.STEEL.contactAttributes();
    String structure = "material=\"dark\" " + FieldMaterialPreset.STEEL.contactAttributes();
    StringBuilder world = new StringBuilder();
    for (double inches : new double[] {27.0, 45.0, 63.0}) {
      world.append(
          String.format(
              Locale.ROOT,
              "<geom name=\"rung_%.0f\" type=\"cylinder\" fromto=\"0 -0.59690 %.5f 0 0.59690 %.5f\""
                  + " size=\"%.6f\" %s/>\n",
              inches,
              inches * INCH,
              inches * INCH,
              RUNG_RADIUS,
              steel));
    }
    for (double side : new double[] {-1.0, 1.0}) {
      world.append(TeaserMjcf.box(0, side * 0.43, 0.9, 0.04, 0.02, 0.9, structure));
      world.append(TeaserMjcf.box(0, side * 0.43, 0.01, 0.4, 0.05, 0.01, structure));
    }
    world.append(
        String.format(
            Locale.ROOT,
            """
            <body name="robot" pos="%.5f 0 0"><freejoint/>
            <inertial pos="0 0 %.3f" mass="%.3f" diaginertia="1.5 1.9 2.8"/>
            """,
            START_X,
            CENTER_HEIGHT,
            CHASSIS_MASS));
    world.append(TeaserMjcf.wheels());
    world.append(
        TeaserMjcf.box(
            0, 0, 0.11, 0.33, 0.33, 0.04, "material=\"blue\" " + TeaserMjcf.ROBOT_CONTACT));
    String fixed = "material=\"frame\" " + TeaserMjcf.VISUAL;
    world.append(TeaserMjcf.box(0, 0, 0.155, 0.28, 0.28, 0.008, fixed));
    world.append(TeaserMjcf.box(0.085, 0, 0.29, 0.012, 0.045, 0.13, fixed));
    world.append("<body name=\"mast\">\n");
    world.append("<joint name=\"mast\" type=\"slide\" axis=\"0 0 1\" range=\"0 0.5\"/>\n");
    String moving = "material=\"steel\" mass=\"" + MAST_MASS / 3.0 + "\"";
    // Upright, hook over the rung, and the lip that keeps the rung inside.
    world.append(TeaserMjcf.box(0.06, 0, 0.24, 0.01, 0.04, 0.21, moving));
    world.append(TeaserMjcf.box(0.01, 0, 0.46, 0.06, 0.04, 0.01, moving));
    world.append(TeaserMjcf.box(-0.045, 0, 0.44, 0.005, 0.04, 0.015, moving));
    world.append("</body></body>\n");
    return TeaserMjcf.document(
        sceneId(),
        "pos=\"2.1 -2.6 1.3\" xyaxes=\"0.78 0.63 0 -0.16 0.20 0.97\" fovy=\"45\"",
        world.toString(),
        String.format(
            Locale.ROOT,
            """
              <contact><exclude body1="robot" body2="mast"/></contact>
              <actuator><position name="winch" joint="mast" kp="%.1f" kv="%.1f"/></actuator>
            """,
            WINCH_STIFFNESS,
            WINCH_DAMPING));
  }

  @Override
  public List<TeaserFrame> simulate(final TeaserSimulation simulation) {
    int robot = simulation.body("robot");
    int hook = simulation.body("mast");
    int mast = simulation.joint("mast");
    TractionDrive drive =
        new TractionDrive(simulation, robot, CHASSIS_MASS + MAST_MASS, CENTER_HEIGHT);
    double setpoint = 0.0;
    double target = 0.0;
    boolean underRung = false;
    boolean latched = false;
    boolean touching = false;
    for (int frame = 0; frame < FRAMES; frame++) {
      double[] state = simulation.state(robot);
      double extension = simulation.bridge().jointPosition(mast);
      double winchPull =
          WINCH_STIFFNESS * (extension - setpoint)
              + WINCH_DAMPING * simulation.bridge().jointVelocity(mast);
      Map<String, Double> metrics = new LinkedHashMap<>();
      metrics.put("chassis_height_m", state[2]);
      metrics.put("lift_speed_mps", state[9]);
      metrics.put("chassis_speed_mps", Math.hypot(state[7], state[8]));
      metrics.put("tilt_deg", tiltDegrees(state));
      metrics.put("mast_extension_m", extension);
      metrics.put("winch_pull_n", winchPull);
      metrics.put("hook_contact", touching ? 1.0 : 0.0);
      metrics.put("contacts", (double) simulation.bridge().activeContactCount());
      boolean latch = underRung && touching && !latched;
      latched |= latch;
      simulation.record(latch ? "climb_latch" : null, metrics);

      for (int step = 0; step < simulation.stepsPerFrame(); step++) {
        double dt = TeaserSimulation.STEP_SECONDS;
        state = simulation.state(robot);
        underRung |= Math.abs(state[0]) < 0.005 && Math.abs(state[7]) < 0.02;
        setpoint =
            underRung
                ? Math.max(0.0, setpoint - CLIMB_SPEED * dt)
                : Math.min(MAST_RAISED, setpoint + RAISE_SPEED * dt);
        // Approach at walking speed, and slow down in time for the rung.
        double wanted = Math.clamp(-3.0 * state[0], -1.0, 1.0);
        target = Math.clamp(wanted, target - 4.0 * dt, target + 4.0 * dt);
        drive.drive(target, 0.0);
        simulation.command("winch", setpoint);
        simulation.step();
        // The mast ignores its own robot, so the only thing it can touch is the tower.
        touching = simulation.isTouching(hook);
      }
    }
    if (!latched) {
      throw new IllegalStateException("The hook never took hold of the rung");
    }
    return simulation.finish();
  }

  /** Returns the angle between the up axis of the robot and the vertical. */
  private static double tiltDegrees(final double[] state) {
    return Math.toDegrees(
        Math.acos(Math.min(1.0, 1.0 - 2.0 * (state[4] * state[4] + state[5] * state[5]))));
  }
}
