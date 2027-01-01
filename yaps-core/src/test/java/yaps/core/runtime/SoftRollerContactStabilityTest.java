// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.nativebridge.RigidBodySnapshot;
import yaps.core.scene.SurfaceMaterial;

/** Squeezes light game pieces between a sprung foam roller and the carpet in live MuJoCo. */
final class SoftRollerContactStabilityTest {

  private static final double STEP_SECONDS = ArenaTestScenes.STEP_SECONDS;
  private static final double BALL_RADIUS = ArenaTestScenes.RADIUS;
  private static final double ROLLER_RADIUS = 0.05;
  private static final int BALL = 0;

  /** How far the roller starts inside the ball, which is what releases an impulse. */
  private static final double OVERLAP_METERS = 0.010;

  private record Sample(double x, double z, double speed) {}

  private static String scene(final double ballMassKilograms, final double ballX) {
    return String.format(
        Locale.ROOT,
        """
        <mujoco model="soft_roller">
          <option cone="pyramidal"/>
          <worldbody>
            <geom name="carpet" type="plane" size="20 20 0.1" condim="6" %s/>
            <body name="ball" pos="%.6f 0 %.6f">
              <freejoint/>
              <geom type="sphere" size="%.6f" mass="%.6f" condim="3" %s/>
            </body>
            <body name="arm" pos="0 0 %.6f">
              <joint name="lift" type="slide" axis="0 0 1" stiffness="2000" damping="40"/>
              <geom type="sphere" size="0.01" mass="0.3" contype="0" conaffinity="0"/>
              <body name="roller">
                <joint name="spin" type="hinge" axis="0 1 0" armature="0.001"/>
                <geom type="cylinder" size="%.6f 0.2" euler="90 0 0" mass="0.3" condim="3"
                    priority="1" %s/>
              </body>
            </body>
          </worldbody>
          <actuator>
            <velocity name="spin" joint="spin" kv="0.5"/>
          </actuator>
        </mujoco>
        """,
        SurfaceMaterial.FRC_CARPET.contactAttributes(),
        ballX,
        BALL_RADIUS,
        BALL_RADIUS,
        ballMassKilograms,
        SurfaceMaterial.FUEL_FOAM.contactAttributes(),
        2.0 * BALL_RADIUS + ROLLER_RADIUS - OVERLAP_METERS,
        ROLLER_RADIUS,
        SurfaceMaterial.FOAM.contactAttributes());
  }

  /** A diverged solver makes the bridge throw, so finishing also rules out a NaN. */
  private static List<Sample> run(
      final String mjcf, final double ballSpeed, final double rollerSpeed, final int steps) {
    PhysicsKernelConfig config = new PhysicsKernelConfig().withSubstepSeconds(STEP_SECONDS);
    List<Sample> samples = new ArrayList<>(steps);
    try (NativePhysicsBridge bridge =
        NativePhysicsBridge.open(NativeLibraryTestSupport.requireMujoco(), config)) {
      bridge.loadMjcf(mjcf);
      bridge.setBodyVelocity(BALL, ballSpeed, 0.0, 0.0, 0.0, ballSpeed / BALL_RADIUS, 0.0);
      for (int step = 0; step < steps; step++) {
        bridge.queueActuatorCommand(0, 2, rollerSpeed / ROLLER_RADIUS, 12.0);
        bridge.step(STEP_SECONDS);
        RigidBodySnapshot ball = bridge.readBodySnapshot(BALL);
        double planar = Math.hypot(ball.linearVelocityXMps(), ball.linearVelocityYMps());
        samples.add(
            new Sample(
                ball.positionXMeters(),
                ball.positionZMeters(),
                Math.hypot(planar, ball.linearVelocityZMps())));
      }
      assertEquals(0, bridge.contactBufferFullWarnings());
      assertEquals(0, bridge.constraintBufferFullWarnings());
    }
    return samples;
  }

  private static double peakSpeed(final List<Sample> samples) {
    return samples.stream().mapToDouble(Sample::speed).max().orElseThrow();
  }

  /** Checks the whole run, so that one bad step in the middle is enough to fail. */
  private static void assertStable(final List<Sample> samples, final double speedLimit) {
    double peak = peakSpeed(samples);
    assertTrue(peak < speedLimit, () -> "peak speed " + peak + " m/s, limit " + speedLimit);
    for (Sample sample : samples) {
      assertEquals(BALL_RADIUS, sample.z(), 0.002, "height of the ball on the carpet");
    }
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.02, 0.05, 0.2155})
  void pieceSqueezedByStalledRollerSettles(final double ballMassKilograms) {
    String mjcf = scene(ballMassKilograms, 0.0);
    List<Sample> samples = run(mjcf, 0.0, 0.0, 1000);
    // The peak is 0.11 to 0.16 m/s. A roller that bounces the ball instead goes well past this.
    assertStable(samples, 0.25);
    assertEquals(0.0, peakSpeed(samples.subList(500, 1000)), 1e-6, "speed after one second");
    assertEquals(0.0, samples.getLast().x(), 1e-6, "the ball must not be squeezed out");
    assertEquals(samples, run(mjcf, 0.0, 0.0, 1000), "a second run must be identical");
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.02, 0.05, 0.2155})
  void pieceFedThroughSpinningRollerSettles(final double ballMassKilograms) {
    String mjcf = scene(ballMassKilograms, -0.12);
    double surfaceSpeed = 4.0;
    // With negative spin the underside of the roller moves towards +X.
    List<Sample> samples = run(mjcf, 1.0, -surfaceSpeed, 4000);
    // A ball that rolls between the roller and the still carpet moves at half the surface speed.
    double grippedSpeed = 0.5 * surfaceSpeed;
    assertStable(samples, 1.05 * grippedSpeed);
    assertTrue(peakSpeed(samples) > 0.8 * grippedSpeed, "the roller must grip the ball");
    assertTrue(samples.getLast().x() > 1.0, "the ball must leave the roller");
    assertEquals(0.0, peakSpeed(samples.subList(3500, 4000)), 0.03, "speed after seven seconds");
    assertEquals(samples, run(mjcf, 1.0, -surfaceSpeed, 4000), "a second run must be identical");
  }
}
