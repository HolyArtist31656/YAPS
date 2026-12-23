// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;

/**
 * Verifies the time, reference point and frame of the body states reported by the native kernel.
 */
@SuppressWarnings("deprecation") // Also covers the older names.
final class NativeBodyStateFrameAndTimingTest {

  private static final double TOLERANCE = 1.0e-9;
  private static final double STEP_SECONDS = 0.02;
  private static final double HALF_TILT_RADIANS = Math.toRadians(15.0);

  private static final String FREE_SPHERE_MJCF =
      """
      <mujoco model="free_sphere">
        <worldbody>
          <body name="sphere" pos="0 0 5">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1.0"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static final String OFFSET_CENTER_OF_MASS_MJCF =
      """
      <mujoco model="offset_center_of_mass">
        <worldbody>
          <body name="offset" pos="0 0 5">
            <freejoint/>
            <geom type="sphere" pos="0.4 0 0" size="0.1" mass="1.0"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static final String GROUNDED_AND_AIRBORNE_MJCF =
      """
      <mujoco model="grounded_and_airborne">
        <worldbody>
          <geom name="floor" type="plane" size="10 10 0.1"/>
          <body name="airborne" pos="0 0 5">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1.0"/>
          </body>
          <body name="grounded" pos="2 0 0.1">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1.0"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static NativePhysicsBridge openBridge(final double gravity, final String mjcf) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            NativeLibraryTestSupport.requireMujoco(),
            SimulationWorldConfig.builder()
                .withGravityMetersPerSecondSquared(gravity)
                .withSubstepSeconds(0.002)
                .withMaxBodies(8)
                .build());
    bridge.loadMjcf(mjcf);
    return bridge;
  }

  /** Hamilton product of two quaternions stored as (w, x, y, z). */
  private static double[] multiply(final double[] left, final double[] right) {
    return new double[] {
      left[0] * right[0] - left[1] * right[1] - left[2] * right[2] - left[3] * right[3],
      left[0] * right[1] + left[1] * right[0] + left[2] * right[3] - left[3] * right[2],
      left[0] * right[2] - left[1] * right[3] + left[2] * right[0] + left[3] * right[1],
      left[0] * right[3] + left[1] * right[2] - left[2] * right[1] + left[3] * right[0]
    };
  }

  /** Orientation after a 30 degree roll followed by a 30 degree pitch about the body Y axis. */
  private static double[] tiltedOrientation() {
    double cos = Math.cos(HALF_TILT_RADIANS);
    double sin = Math.sin(HALF_TILT_RADIANS);
    return multiply(new double[] {cos, sin, 0.0, 0.0}, new double[] {cos, 0.0, sin, 0.0});
  }

  private static void assertAngularVelocity(
      final double[] expected, final RigidBodySnapshot actual) {
    assertEquals(expected[0], actual.angularVelocityXRps(), TOLERANCE);
    assertEquals(expected[1], actual.angularVelocityYRps(), TOLERANCE);
    assertEquals(expected[2], actual.angularVelocityZRps(), TOLERANCE);
  }

  @Test
  void constantVelocityBodyPositionMatchesReportedTime() {
    try (NativePhysicsBridge bridge = openBridge(0.0, FREE_SPHERE_MJCF)) {
      bridge.setBodyVelocity(0, 4.5, -1.25, 0.75, 0.0, 0.0, 0.0);
      for (int tick = 1; tick <= 5; tick++) {
        bridge.step(STEP_SECONDS);
        double seconds = tick * STEP_SECONDS;
        assertEquals(seconds, bridge.simulatedTimeSeconds(), 1.0e-12);
        RigidBodySnapshot body = bridge.readBodySnapshot(0);
        assertEquals(4.5 * seconds, body.positionXMeters(), TOLERANCE);
        assertEquals(-1.25 * seconds, body.positionYMeters(), TOLERANCE);
        assertEquals(5.0 + 0.75 * seconds, body.positionZMeters(), TOLERANCE);
        assertEquals(4.5, body.linearVelocityXMps(), TOLERANCE);
      }
    }
  }

  private static double[] allValues(final RigidBodySnapshot body) {
    return new double[] {
      body.positionXMeters(),
      body.positionYMeters(),
      body.positionZMeters(),
      body.quaternionW(),
      body.quaternionX(),
      body.quaternionY(),
      body.quaternionZ(),
      body.linearVelocityXMps(),
      body.linearVelocityYMps(),
      body.linearVelocityZMps(),
      body.angularVelocityXRps(),
      body.angularVelocityYRps(),
      body.angularVelocityZRps()
    };
  }

  @Test
  void worldFrameSpinRoundTripsOnTiltedBody() {
    double[] spin = {1.5, -2.0, 3.0};
    double[] start = tiltedOrientation();
    try (NativePhysicsBridge bridge = openBridge(0.0, FREE_SPHERE_MJCF)) {
      bridge.step(STEP_SECONDS);
      bridge.setBodyPose(0, 0.0, 0.0, 5.0, start[0], start[1], start[2], start[3], true);
      bridge.setBodyVelocity(0, 0.0, 0.0, 0.0, spin[0], spin[1], spin[2]);
      double[] copied = new double[NativePhysicsBridge.BODY_STATE_VALUES];
      bridge.copyBodyState(0, copied);
      assertAngularVelocity(spin, bridge.readBodySnapshot(0));
      assertArrayEquals(allValues(bridge.readBodySnapshot(0)), copied);

      // A sphere has equal inertia on every axis, so a free one keeps its world-frame spin.
      bridge.step(STEP_SECONDS);
      RigidBodySnapshot body = bridge.readBodySnapshot(0);
      assertAngularVelocity(spin, body);

      // Two matching frame errors would cancel above, so also check which way the body turned.
      double rate = Math.sqrt(spin[0] * spin[0] + spin[1] * spin[1] + spin[2] * spin[2]);
      double half = 0.5 * rate * STEP_SECONDS;
      double scale = Math.sin(half) / rate;
      double[] turn = {Math.cos(half), spin[0] * scale, spin[1] * scale, spin[2] * scale};
      double[] expected = multiply(turn, start);
      assertEquals(expected[0], body.quaternionW(), TOLERANCE);
      assertEquals(expected[1], body.quaternionX(), TOLERANCE);
      assertEquals(expected[2], body.quaternionY(), TOLERANCE);
      assertEquals(expected[3], body.quaternionZ(), TOLERANCE);
    }
  }

  @Test
  void linearVelocityIsReportedAtBodyOriginRatherThanCenterOfMass() {
    try (NativePhysicsBridge bridge = openBridge(0.0, OFFSET_CENTER_OF_MASS_MJCF)) {
      bridge.step(STEP_SECONDS);
      bridge.setBodyVelocity(0, 1.0, 0.0, 0.0, 0.0, 0.0, 3.0);
      RigidBodySnapshot body = bridge.readBodySnapshot(0);
      // The center of mass itself moves at (1.0, 1.2, 0.0) m/s.
      assertEquals(1.0, body.linearVelocityXMps(), TOLERANCE);
      assertEquals(0.0, body.linearVelocityYMps(), TOLERANCE);
      assertEquals(3.0, body.angularVelocityZRps(), TOLERANCE);
    }
  }

  @Test
  void readingAfterTeleportDoesNotAdvanceOrDisturbTheSimulation() {
    try (NativePhysicsBridge observed = openBridge(-9.80665, GROUNDED_AND_AIRBORNE_MJCF);
        NativePhysicsBridge unobserved = openBridge(-9.80665, GROUNDED_AND_AIRBORNE_MJCF)) {
      observed.step(STEP_SECONDS);
      unobserved.step(STEP_SECONDS);
      observed.setBodyPose(0, 1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0, false);
      unobserved.setBodyPose(0, 1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0, false);
      assertEquals(3.0, observed.readBodySnapshot(0).positionZMeters(), TOLERANCE);
      assertEquals(STEP_SECONDS, observed.simulatedTimeSeconds(), 1.0e-12);

      observed.step(STEP_SECONDS);
      unobserved.step(STEP_SECONDS);
      assertEquals(unobserved.readBodySnapshot(0), observed.readBodySnapshot(0));
      assertEquals(unobserved.readBodySnapshot(1), observed.readBodySnapshot(1));
    }
  }

  @Test
  void contactFlagsDistinguishGroundedFromAirborneBody() {
    try (NativePhysicsBridge bridge = openBridge(-9.80665, GROUNDED_AND_AIRBORNE_MJCF)) {
      for (int tick = 0; tick < 10; tick++) {
        bridge.step(STEP_SECONDS);
      }
      assertEquals(1, bridge.activeContactCount());
      assertEquals(0, bridge.readBodySnapshot(0).contactFlags());
      assertEquals(1, bridge.readBodySnapshot(1).contactFlags());
    }
  }
}
