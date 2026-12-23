// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.verification;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;

/**
 * Tier 1 analytical physics verification suite validating MuJoCo 4.1.0 free-fall kinematics,
 * analytic carpet-plane contact equilibrium, and bit-exact single-platform determinism across Java
 * 25 FFM.
 */
@SuppressWarnings("deprecation") // Also covers the older names.
public final class AnalyticalPhysicsVerificationTest {

  private static final String FREE_FALL_SPHERE_MJCF =
      """
      <mujoco model="free_fall_sphere">
        <option integrator="RK4"/>
        <worldbody>
          <body name="sphere" pos="0 0 10">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1.0"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static final String CARPET_FLOOR_CONTACT_MJCF =
      """
      <mujoco model="carpet_floor_contact">
        <worldbody>
          <geom name="carpet_floor" type="plane" size="20 20 0.1" friction="1.0 0.005 0.0001"/>
          <body name="game_piece" pos="0 0 1.0">
            <freejoint/>
            <geom type="sphere" size="0.25" mass="0.5"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static Path requireNativeLibraryPath() {
    final String configuredPath = System.getProperty("yaps.native.library", "");
    Assumptions.assumeFalse(
        configuredPath.isBlank(), "yaps.native.library property not set; skipping MuJoCo test");
    final Path path = Path.of(configuredPath);
    Assumptions.assumeTrue(
        Files.isRegularFile(path), "Configured native library does not exist: " + path);
    return path;
  }

  @Test
  void freeFallSphereMatchesClosedFormKinematics() {
    final Path libraryPath = requireNativeLibraryPath();
    final double gravity = SimulationWorldConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED;
    final SimulationWorldConfig config =
        SimulationWorldConfig.builder()
            .withGravityMetersPerSecondSquared(gravity)
            .withSubstepSeconds(0.001)
            .build();

    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      Assumptions.assumeTrue(bridge.isMujocoEnabled(), "MuJoCo backend not enabled in native lib");
      bridge.loadMjcf(FREE_FALL_SPHERE_MJCF);

      final double durationSeconds = 0.5;
      bridge.step(durationSeconds);

      assertEquals(1, bridge.bodyCount());
      final RigidBodySnapshot sphere = bridge.readBodySnapshot(0);
      final double expectedZ = 10.0 + 0.5 * gravity * durationSeconds * durationSeconds;
      final double expectedVz = gravity * durationSeconds;

      assertEquals(expectedZ, sphere.positionZMeters(), 1e-4);
      assertEquals(expectedVz, sphere.linearVelocityZMps(), 1e-3);
      assertEquals(0.0, sphere.positionXMeters(), 1e-9);
      assertEquals(0.0, sphere.positionYMeters(), 1e-9);
    }
  }

  @Test
  void sphereSettlesOnAnalyticCarpetPlaneWithoutTunneling() {
    final Path libraryPath = requireNativeLibraryPath();
    final SimulationWorldConfig config =
        SimulationWorldConfig.builder().withSubstepSeconds(0.001).build();

    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      Assumptions.assumeTrue(bridge.isMujocoEnabled(), "MuJoCo backend not enabled in native lib");
      bridge.loadMjcf(CARPET_FLOOR_CONTACT_MJCF);

      for (int tick = 0; tick < 100; tick++) {
        bridge.step(0.02);
      }

      assertEquals(1, bridge.bodyCount());
      final RigidBodySnapshot piece = bridge.readBodySnapshot(0);
      assertEquals(0.25, piece.positionZMeters(), 0.005);
      assertTrue(Math.abs(piece.linearVelocityZMps()) < 0.02);
      assertTrue(bridge.activeContactCount() > 0);
    }
  }

  @Test
  void identicalMujocoRunsProduceBitExactSnapshots() {
    final Path libraryPath = requireNativeLibraryPath();
    final SimulationWorldConfig config =
        SimulationWorldConfig.builder()
            .withSubstepSeconds(0.001)
            .withDeterministicSeed(42L)
            .build();

    final RigidBodySnapshot runOne;
    final RigidBodySnapshot runTwo;
    try (NativePhysicsBridge first = NativePhysicsBridge.open(libraryPath, config)) {
      Assumptions.assumeTrue(first.isMujocoEnabled(), "MuJoCo backend not enabled in native lib");
      first.loadMjcf(CARPET_FLOOR_CONTACT_MJCF);
      first.step(1.0);
      runOne = first.readBodySnapshot(0);
    }
    try (NativePhysicsBridge second = NativePhysicsBridge.open(libraryPath, config)) {
      second.loadMjcf(CARPET_FLOOR_CONTACT_MJCF);
      second.step(1.0);
      runTwo = second.readBodySnapshot(0);
    }

    assertEquals(
        Double.doubleToRawLongBits(runOne.positionZMeters()),
        Double.doubleToRawLongBits(runTwo.positionZMeters()));
    assertEquals(
        Double.doubleToRawLongBits(runOne.linearVelocityZMps()),
        Double.doubleToRawLongBits(runTwo.linearVelocityZMps()));
  }
}
