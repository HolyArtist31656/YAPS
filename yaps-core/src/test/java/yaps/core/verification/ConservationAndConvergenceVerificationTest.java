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
import yaps.core.scene.ArticulatedArmSpec;
import yaps.core.scene.CascadingElevatorSpec;
import yaps.core.scene.FieldBoundarySpec;
import yaps.core.scene.MjcfSceneBuilder;
import yaps.core.scene.SurfaceMaterial;

/**
 * Tier 2 (energy conservation and monotonic dissipation), Tier 3 (step-size halving convergence),
 * Featherstone cascading-elevator kinematics, and headless throughput verification tests.
 */
@SuppressWarnings("deprecation") // Also covers the older names.
public final class ConservationAndConvergenceVerificationTest {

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
  void undampedArticulatedArmConservesTotalMechanicalEnergyInRk4() {
    final Path libraryPath = requireNativeLibraryPath();
    final double gravity =
        Math.abs(SimulationWorldConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED);
    final double mass = 2.0;
    final double length = 0.8;
    final double pivotZ = 2.0;

    final String mjcf =
        MjcfSceneBuilder.named("conservative_arm")
            .withIntegrator("RK4")
            .withArticulatedArm(
                new ArticulatedArmSpec("arm", 0.0, 0.0, pivotZ, mass, length, 0.0, 0.0))
            .build();

    final SimulationWorldConfig config =
        SimulationWorldConfig.builder().withSubstepSeconds(0.001).build();

    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      Assumptions.assumeTrue(bridge.isMujocoEnabled(), "MuJoCo backend not enabled");
      bridge.loadMjcf(mjcf);

      final double initialEnergy = mass * gravity * pivotZ;
      for (int tick = 0; tick < 50; tick++) {
        bridge.step(0.02);
        final RigidBodySnapshot arm = bridge.readBodySnapshot(0);
        // Tip position in world frame from pivot + rotated arm vector (length, 0, 0).
        final double qw = arm.quaternionW();
        final double qx = arm.quaternionX();
        final double qy = arm.quaternionY();
        final double qz = arm.quaternionZ();
        final double rz = 2.0 * (qx * qz - qw * qy);
        final double tipZ = arm.positionZMeters() + length * rz;
        final double omegaY = arm.angularVelocityYRps();
        final double kinetic = 0.5 * mass * (length * omegaY) * (length * omegaY);
        final double potential = mass * gravity * tipZ;
        final double totalEnergy = kinetic + potential;
        assertEquals(initialEnergy, totalEnergy, initialEnergy * 0.002);
      }
    }
  }

  @Test
  void stepSizeHalvingReducesEulerIntegrationErrorMonotonically() {
    final Path libraryPath = requireNativeLibraryPath();
    final String mjcf =
        MjcfSceneBuilder.named("convergence_arm")
            .withIntegrator("Euler")
            .withArticulatedArm(new ArticulatedArmSpec("arm", 0.0, 0.0, 2.0, 2.0, 0.8, 0.0, 0.0))
            .build();

    // The arm angle carries Euler's first-order error. Angular velocity does not: released from
    // rest, semi-implicit Euler is second-order accurate in it, which is asserted separately below.
    final RigidBodySnapshot reference = runArm(libraryPath, mjcf, 0.00025);
    final RigidBodySnapshot coarse = runArm(libraryPath, mjcf, 0.004);
    final RigidBodySnapshot medium = runArm(libraryPath, mjcf, 0.002);
    final RigidBodySnapshot fine = runArm(libraryPath, mjcf, 0.001);
    final double errCoarse = Math.abs(armAngleRadians(coarse) - armAngleRadians(reference));
    final double errMedium = Math.abs(armAngleRadians(medium) - armAngleRadians(reference));
    final double errFine = Math.abs(armAngleRadians(fine) - armAngleRadians(reference));

    assertTrue(errCoarse > 1e-4, "Coarse Euler error should be observable");
    assertTrue(errMedium < errCoarse * 0.6, "Halving dt (4ms -> 2ms) must cut Euler error ~2x");
    assertTrue(errFine < errMedium * 0.6, "Halving dt (2ms -> 1ms) must cut Euler error ~2x");

    // A state read one substep late would add a first-order error here and fail both checks.
    final double omega = reference.angularVelocityYRps();
    final double omegaErrCoarse = Math.abs(coarse.angularVelocityYRps() - omega);
    final double omegaErrMedium = Math.abs(medium.angularVelocityYRps() - omega);
    assertTrue(omegaErrCoarse < 1e-3, "Angular velocity must match the reported time");
    assertTrue(omegaErrMedium < omegaErrCoarse * 0.3, "Halving dt must cut omega error ~4x");
  }

  @Test
  void cascadingElevatorCouplesCarriageAtTwiceStageOneTravel() {
    final Path libraryPath = requireNativeLibraryPath();
    final String mjcf =
        MjcfSceneBuilder.named("cascading_elevator_scene")
            .withIntegrator("RK4")
            .withCascadingElevator(
                new CascadingElevatorSpec("elevator", 0.0, 0.0, 0.2, 3.0, 2.0, 0.8, 1.5, 2.0))
            .build();

    final SimulationWorldConfig config =
        SimulationWorldConfig.builder().withSubstepSeconds(0.001).build();

    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      Assumptions.assumeTrue(bridge.isMujocoEnabled(), "MuJoCo backend not enabled");
      bridge.loadMjcf(mjcf);

      // Apply upward force exceeding cascading gravity load (3*g + 2*2*g ~ 68.6 N).
      for (int tick = 0; tick < 20; tick++) {
        bridge.queueActuatorCommand(0, 1, 140.0, 12.0);
        bridge.step(0.02);
      }

      assertEquals(2, bridge.bodyCount());
      final RigidBodySnapshot stageOne = bridge.readBodySnapshot(0);
      final RigidBodySnapshot carriage = bridge.readBodySnapshot(1);
      final double stageOneDelta = stageOne.positionZMeters() - 0.2;
      final double carriageDelta = carriage.positionZMeters() - 0.2;

      assertTrue(stageOneDelta > 0.1, "Stage 1 should lift significantly under 140 N drive");
      assertEquals(stageOneDelta * 2.0, carriageDelta, 0.015);
    }
  }

  @Test
  void headlessSceneExceedsTenTimesRealTimeThroughput() {
    final Path libraryPath = requireNativeLibraryPath();
    final MjcfSceneBuilder builder =
        MjcfSceneBuilder.named("headless_throughput_benchmark")
            .withIntegrator("Euler")
            .withFieldBoundary(FieldBoundarySpec.STANDARD_FRC);
    for (int i = 0; i < 10; i++) {
      builder.withFreeSphere(
          "piece_" + i, -2.0 + i * 0.45, 0.0, 0.6, 0.12, 0.24, SurfaceMaterial.FOAM);
    }
    final String mjcf = builder.build();
    final SimulationWorldConfig config =
        SimulationWorldConfig.builder().withSubstepSeconds(0.001).build();

    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      Assumptions.assumeTrue(bridge.isMujocoEnabled(), "MuJoCo backend not enabled");
      bridge.loadMjcf(mjcf);

      final long startNanos = System.nanoTime();
      for (int tick = 0; tick < 50; tick++) {
        bridge.step(0.02);
      }
      final double elapsedSeconds = (System.nanoTime() - startNanos) * 1e-9;
      assertEquals(1000L, bridge.totalSubstepsExecuted());
      assertTrue(
          elapsedSeconds < 0.2,
          "1.0 s of 10-piece 1 kHz physics should complete well under 200 ms; took "
              + elapsedSeconds
              + " s");
    }
  }

  private static double armAngleRadians(final RigidBodySnapshot arm) {
    return 2.0 * Math.atan2(arm.quaternionY(), arm.quaternionW());
  }

  private static RigidBodySnapshot runArm(
      final Path libraryPath, final String mjcf, final double substepSeconds) {
    final SimulationWorldConfig config =
        SimulationWorldConfig.builder().withSubstepSeconds(substepSeconds).build();
    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(libraryPath, config)) {
      Assumptions.assumeTrue(bridge.isMujocoEnabled(), "MuJoCo backend not enabled");
      bridge.loadMjcf(mjcf);
      bridge.step(0.4);
      return bridge.readBodySnapshot(0);
    }
  }
}
