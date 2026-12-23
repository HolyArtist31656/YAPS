// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.RigidBodySnapshot;

/**
 * Verifies in live MuJoCo that mechanism joint limits given in radians are applied in radians. Read
 * as degrees, every limit here would stop its joint within about 0.05 rad of zero.
 */
@SuppressWarnings("deprecation") // Also covers the older names.
final class ArticulatedMechanismJointLimitUnitsTest {

  private static final double LIMIT_TOLERANCE_RADIANS = 0.02;
  private static final double TICK_SECONDS = 0.02;
  private static final int CHASSIS = 0;

  private static NativePhysicsBridge open(final String mjcf) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            NativeLibraryTestSupport.requireMujoco(),
            SimulationWorldConfig.builder().withSubstepSeconds(0.001).withMaxBodies(16).build());
    bridge.loadMjcf(mjcf);
    return bridge;
  }

  private static ArticulatedMechanismMjcfBuilder robot() {
    return ArticulatedMechanismMjcfBuilder.create()
        .withChassis(52.0, 0.60, 0.0508)
        .withEllipticSwerveModules(1.15);
  }

  /** Twist of {@code child} relative to {@code parent} about the given local axis, in radians. */
  private static double hingeAngle(
      final RigidBodySnapshot parent, final RigidBodySnapshot child, final boolean yaw) {
    double pw = parent.quaternionW();
    double px = -parent.quaternionX();
    double py = -parent.quaternionY();
    double pz = -parent.quaternionZ();
    double cw = child.quaternionW();
    double cx = child.quaternionX();
    double cy = child.quaternionY();
    double cz = child.quaternionZ();
    double w = pw * cw - px * cx - py * cy - pz * cz;
    double y = pw * cy - px * cz + py * cw + pz * cx;
    double z = pw * cz + px * cy - py * cx + pz * cw;
    double angle = 2.0 * Math.atan2(yaw ? z : y, w);
    return Math.IEEEremainder(angle, 2.0 * Math.PI);
  }

  /** Drives one hinge with a constant torque and returns {furthest angle, final angle}. */
  private static double[] drive(
      final NativePhysicsBridge bridge,
      final int body,
      final boolean yaw,
      final double torqueNm,
      final double seconds) {
    double furthest = 0.0;
    double angle = 0.0;
    for (int tick = 0; tick < Math.round(seconds / TICK_SECONDS); tick++) {
      bridge.queueActuatorCommand(0, 1, torqueNm, 12.0);
      bridge.step(TICK_SECONDS);
      angle = hingeAngle(bridge.readBodySnapshot(CHASSIS), bridge.readBodySnapshot(body), yaw);
      if (Math.abs(angle) > Math.abs(furthest)) {
        furthest = angle;
      }
    }
    return new double[] {furthest, angle};
  }

  @Test
  void turretTurnsPastNinetyDegreesAndStopsAtItsRadianLimits() {
    String mjcf = robot().withTurret(2.8, -2.0, 2.5, 0.025).buildMjcf();
    try (NativePhysicsBridge bridge = open(mjcf)) {
      double[] forward = drive(bridge, 1, true, 1.0, 3.0);
      assertTrue(forward[0] > 0.5 * Math.PI, "Turret stopped at " + forward[0] + " rad");
      assertEquals(2.5, forward[1], LIMIT_TOLERANCE_RADIANS);
      double[] reverse = drive(bridge, 1, true, -1.0, 4.0);
      assertEquals(-2.0, reverse[1], LIMIT_TOLERANCE_RADIANS);
    }
  }

  @Test
  void turretWithDefaultHalfTurnRangePassesNinetyDegrees() {
    String mjcf = robot().withTurret(2.8, -Math.PI, Math.PI, 0.025).buildMjcf();
    try (NativePhysicsBridge bridge = open(mjcf)) {
      double[] forward = drive(bridge, 1, true, 1.0, 1.0);
      assertTrue(forward[0] > 1.57, "Turret stopped at " + forward[0] + " rad");
    }
  }

  @Test
  void armReachesItsUpperLimitAndStopsThere() {
    String mjcf = robot().withPivotingArm(3.2, 0.65, -0.35, 1.75, 0.05).buildMjcf();
    try (NativePhysicsBridge bridge = open(mjcf)) {
      double[] down = drive(bridge, 1, false, 6.0, 3.0);
      assertTrue(down[0] >= 1.70, "Arm stopped at " + down[0] + " rad");
      assertEquals(1.75, down[1], LIMIT_TOLERANCE_RADIANS);
      double[] up = drive(bridge, 1, false, -25.0, 3.0);
      assertEquals(-0.35, up[1], LIMIT_TOLERANCE_RADIANS);
    }
  }
}
