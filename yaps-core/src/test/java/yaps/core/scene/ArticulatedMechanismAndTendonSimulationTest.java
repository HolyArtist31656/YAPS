// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;

final class ArticulatedMechanismAndTendonSimulationTest {

  private static final Path NATIVE_LIB = Path.of("../yaps-native/build/libyaps_native.so");

  @Test
  void compilesAndStepsFullArticulatedTendonAndEllipticSwerveRobotInMujoco() {
    String mjcf =
        ArticulatedMechanismMjcfBuilder.create()
            .withChassis(52.0, 0.60, 0.0508)
            .withEllipticSwerveModules(1.15)
            .withTendonElevator(1.25, 3.5, 4.0, 0.04)
            .withTurret(2.8, -Math.PI, Math.PI, 0.025)
            .withPivotingArm(3.2, 0.65, -0.35, 1.75, 0.05)
            .buildMjcf();
    assertTrue(mjcf.contains("cone=\"elliptic\""));
    assertTrue(mjcf.contains("<tendon><spatial name=\"elevator_rigging\""));
    assertTrue(mjcf.contains("swerve_fl"));
    assertTrue(mjcf.contains("pivoting_arm"));

    if (!Files.isRegularFile(NATIVE_LIB)) {
      return;
    }
    SimulationWorldConfig cfg =
        new SimulationWorldConfig(
            SimulationWorldConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED, 0.001, 2027L, 32, 16);
    try (NativePhysicsBridge bridge = NativePhysicsBridge.open(NATIVE_LIB, cfg)) {
      bridge.loadMjcf(mjcf);
      int maxContacts = 0;
      for (int step = 0; step < 1000; step++) {
        bridge.setBodyWrench(0, 900.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        bridge.step(0.001);
        maxContacts = Math.max(maxContacts, bridge.activeContactCount());
      }
      assertTrue(bridge.bodyCount() >= 5, "Expected chassis + 4 articulated sub-bodies");
      assertTrue(maxContacts >= 4, "Expected all 4 elliptic swerve wheels to contact carpet");
      RigidBodySnapshot chassis = bridge.readBodySnapshot(0);
      assertTrue(Double.isFinite(chassis.positionXMeters()) && chassis.positionXMeters() > 2.2);
      double qNorm =
          Math.sqrt(
              chassis.quaternionW() * chassis.quaternionW()
                  + chassis.quaternionX() * chassis.quaternionX()
                  + chassis.quaternionY() * chassis.quaternionY()
                  + chassis.quaternionZ() * chassis.quaternionZ());
      assertTrue(Math.abs(qNorm - 1.0) < 1e-6, "Quaternion drifted: " + qNorm);
    }
  }
}
