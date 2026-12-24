// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Volts;

import org.junit.jupiter.api.Test;
import org.wpilib.math.kinematics.ChassisVelocities;
import yaps.core.config.RobotSimConfig;
import yaps.core.exceptions.RobotSimConfigurationException;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.telemetry.SimWorldTelemetrySink;

/** Covers the settings of a {@link SimWorld} that can change while it runs, and their lock. */
final class SimWorldRuntimeTuningTest {

  /** Toward the red wall, which the robots face at the start. */
  private static final ChassisVelocities FORWARD = new ChassisVelocities(-4.0, 0.0, 0.0);

  private static SimWorldConfig headless() {
    return new SimWorldConfig(new RobotSimConfig()).withHeadless(true);
  }

  private static double metersDriven(final SimWorld world, final int periods) {
    double start = world.getSimPose().getX();
    world.setFieldRelativeChassisSpeeds(FORWARD);
    for (int i = 0; i < periods; i++) {
      world.simIterate();
    }
    return start - world.getSimPose().getX();
  }

  /** With the wheels at the edge of grip, distance from rest is proportional to friction. */
  @Test
  void aSlipperyCarpetSlowsTheRobotDown() {
    try (SimWorld normal = new SimWorld(headless());
        SimWorld slippery = new SimWorld(headless());
        SimWorld ice = new SimWorld(headless())) {
      slippery.setCarpetFrictionScale(0.25);
      ice.setCarpetFrictionScale(0.0);
      double normalMeters = metersDriven(normal, 10);
      double slipperyMeters = metersDriven(slippery, 10);
      assertEquals(0.25, slippery.getCarpetFrictionScale());
      assertTrue(normalMeters > 0.1, "drove " + normalMeters);
      assertEquals(0.25, slipperyMeters / normalMeters, 0.05);
      assertEquals(0.0, metersDriven(ice, 10));
    }
  }

  @Test
  void theCarpetIsTheSameForAllRobots() {
    SimWorldConfig config =
        new SimWorldConfig(new RobotSimConfig()).withRobotCount(2).withNativeRequired(true);
    double[] meters = new double[2];
    for (int k = 0; k < 2; k++) {
      try (SimWorld world = new SimWorld(config, NativeLibraryTestSupport.requireMujoco())) {
        world.setCarpetFrictionScale(k == 0 ? 1.0 : 0.25);
        SimRobot other = world.getRobot(1);
        double start = other.getSimPose().getX();
        other.setFieldRelativeChassisSpeeds(FORWARD);
        for (int i = 0; i < 10; i++) {
          world.simIterate();
        }
        meters[k] = start - other.getSimPose().getX();
      }
    }
    assertEquals(0.25, meters[1] / meters[0], 0.05);
  }

  @Test
  void raisingTheBrownoutVoltageCutsTheMotorsOff() {
    try (SimWorld world = new SimWorld(headless())) {
      assertEquals(new RobotSimConfig().getBrownoutVoltage(), world.getBrownoutVoltage());
      assertFalse(world.isBrownedOut());
      world.setBrownoutVoltage(Volts.of(13.5));
      assertEquals(13.5, world.getBrownoutVoltage().in(Volts));
      assertTrue(world.isBrownedOut());
      assertEquals(0.0, metersDriven(world, 10), 1.0e-6);
      world.setBrownoutVoltage(Volts.of(6.3));
      assertTrue(metersDriven(world, 10) > 0.1);
    }
  }

  @Test
  void writingTheConfiguredValuesChangesNothing() {
    try (SimWorld untouched = new SimWorld(headless());
        SimWorld written = new SimWorld(headless())) {
      untouched.setFieldRelativeChassisSpeeds(FORWARD);
      written.setFieldRelativeChassisSpeeds(FORWARD);
      for (int i = 0; i < 50; i++) {
        written.setCarpetFrictionScale(1.0);
        written.setBrownoutVoltage(written.getBrownoutVoltage());
        untouched.simIterate();
        written.simIterate();
        assertEquals(untouched.getSnapshot(), written.getSnapshot());
      }
      assertFalse(written.isTunedRun());
    }
  }

  @Test
  void aTunedRunStaysTunedAfterChangingTheValueBack() {
    try (SimWorld friction = new SimWorld(headless());
        SimWorld brownout = new SimWorld(headless())) {
      friction.setCarpetFrictionScale(0.9);
      assertTrue(friction.isTunedRun());
      friction.setCarpetFrictionScale(1.0);
      assertTrue(friction.isTunedRun());

      var configured = brownout.getBrownoutVoltage();
      brownout.setBrownoutVoltage(Volts.of(7.0));
      brownout.setBrownoutVoltage(configured);
      assertTrue(brownout.isTunedRun());
    }
  }

  @Test
  void impossibleValuesAreRefusedAndChangeNothing() {
    try (SimWorld world = new SimWorld(headless())) {
      for (double scale : new double[] {-0.1, 2.1, Double.NaN, Double.POSITIVE_INFINITY}) {
        assertThrows(IllegalArgumentException.class, () -> world.setCarpetFrictionScale(scale));
      }
      for (double volts : new double[] {-1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
        assertThrows(
            IllegalArgumentException.class, () -> world.setBrownoutVoltage(Volts.of(volts)));
      }
      assertEquals(1.0, world.getCarpetFrictionScale());
      assertEquals(new RobotSimConfig().getBrownoutVoltage(), world.getBrownoutVoltage());
      assertFalse(world.isTunedRun());
    }
  }

  @Test
  void theDeterminismLockRefusesEveryChange() {
    assertFalse(headless().isDeterminismLocked());
    SimWorldConfig locked = headless().withDeterminismLock(true);
    assertTrue(locked.isDeterminismLocked());
    try (SimWorld world = new SimWorld(locked)) {
      // The world copied the config, so opening the lock now is too late.
      locked.withDeterminismLock(false);
      String message =
          String.valueOf(
              assertThrows(IllegalStateException.class, () -> world.setCarpetFrictionScale(0.5))
                  .getMessage());
      assertTrue(message.contains("withDeterminismLock(true)"), message);
      assertThrows(IllegalStateException.class, () -> world.setBrownoutVoltage(Volts.of(7.0)));
      assertEquals(1.0, world.getCarpetFrictionScale());
      assertFalse(world.isTunedRun());
      assertTrue(metersDriven(world, 10) > 0.1);
    }
  }

  @Test
  void theDeterminismLockRefusesASinkThatTunes() {
    SimWorldTelemetrySink tuning =
        new SimWorldTelemetrySink() {
          @Override
          public void publish(final SimWorld world) {
            world.setCarpetFrictionScale(0.5);
          }

          @Override
          public boolean isLiveTuning() {
            return true;
          }
        };
    SimWorldConfig config = headless().withTelemetrySink(tuning).withDeterminismLock(true);
    String message =
        String.valueOf(
            assertThrows(RobotSimConfigurationException.class, () -> new SimWorld(config))
                .getMessage());
    assertTrue(message.contains("withDeterminismLock"), message);
    assertTrue(message.contains("withLiveTuning(true)"), message);

    // Sinks that only read are fine, and a lambda is one of them.
    try (SimWorld world =
        new SimWorld(headless().withTelemetrySink(running -> {}).withDeterminismLock(true))) {
      assertDoesNotThrow(world::updateTelemetry);
    }
  }
}
