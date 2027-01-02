// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.scene;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.scene.FourBarLoopClosure.Geometry;
import yaps.core.scene.FourBarLoopClosure.PinSide;
import yaps.core.scene.FourBarLoopClosure.Pose;

final class FourBarLoopClosureTest {

  private static final double TIMESTEP = 0.001;
  private static final double START = Math.toRadians(45.0);
  private static final double TRAVEL = Math.toRadians(90.0);
  private static final Geometry GEOMETRY = new Geometry(0.30, 0.02, 0.15, 0.30, 0.25);

  private static FourBarLoopClosure closure(final Pose home) {
    return new FourBarLoopClosure("intake", GEOMETRY, home, 0.004, 1.0);
  }

  private static FourBarLoopClosure closure() {
    return closure(FourBarLoopClosure.solve(GEOMETRY, START, PinSide.LEFT));
  }

  private static String scene(final FourBarLoopClosure loop, final String excludes) {
    return "<mujoco><worldbody>"
        + loop.bodiesMjcf(0.01, 0.3)
        + "</worldbody><equality>"
        + loop.equalityMjcf()
        + "</equality><contact>"
        + excludes
        + "</contact><actuator><position joint=\""
        + loop.crankBodyName()
        + "_joint\" kp=\"400\" kv=\"10\"/></actuator></mujoco>";
  }

  private static NativePhysicsBridge open() {
    PhysicsKernelConfig config = new PhysicsKernelConfig().withSubstepSeconds(TIMESTEP);
    return NativePhysicsBridge.open(NativeLibraryTestSupport.requireMujoco(), config);
  }

  private static Pose readPose(final NativePhysicsBridge bridge, final FourBarLoopClosure loop) {
    Pose home = loop.home();
    double crank = joint(bridge, loop.crankBodyName());
    double coupler = joint(bridge, loop.couplerBodyName());
    double rocker = joint(bridge, loop.rockerBodyName());
    // The coupler joint turns against the crank, and every joint is 0 in the home pose.
    return new Pose(
        home.crankRadians() + crank,
        home.couplerRadians() + crank + coupler,
        home.rockerRadians() + rocker);
  }

  private static double joint(final NativePhysicsBridge bridge, final String bodyName) {
    return bridge.jointPosition(bridge.jointNames().indexOf(bodyName + "_joint"));
  }

  @ParameterizedTest
  @EnumSource(PinSide.class)
  void solvedPosesCloseTheLoopAcrossNinetyDegrees(final PinSide side) {
    FourBarLoopClosure loop = closure();
    for (int degree = 0; degree <= 90; degree++) {
      double crank = START + Math.toRadians(degree);
      Pose pose = FourBarLoopClosure.solve(GEOMETRY, crank, side);
      assertEquals(crank, pose.crankRadians());
      assertTrue(loop.anchorErrorMeters(pose) <= 1e-12, side + " at " + degree + " deg");
      double pinX = 0.15 * Math.cos(crank);
      double pinZ = 0.15 * Math.sin(crank);
      double cross =
          (0.30 - pinX) * Math.sin(pose.couplerRadians())
              - (0.02 - pinZ) * Math.cos(pose.couplerRadians());
      assertTrue(side == PinSide.LEFT ? cross > 0.0 : cross < 0.0, side + " at " + degree + " deg");
    }
  }

  @Test
  void rejectsCrankAnglesThatTheLinksCannotReach() {
    Geometry shortLinks = new Geometry(0.30, 0.0, 0.15, 0.10, 0.10);
    assertThrows(
        IllegalArgumentException.class,
        () -> FourBarLoopClosure.solve(shortLinks, Math.PI, PinSide.LEFT));
    assertThrows(
        IllegalArgumentException.class,
        () -> FourBarLoopClosure.solve(GEOMETRY, Double.NaN, PinSide.LEFT));
  }

  @Test
  void timeConstantMustBeAtLeastTwoTimesteps() {
    FourBarLoopClosure loop = closure();
    assertDoesNotThrow(() -> loop.validate(0.002));
    IllegalArgumentException error =
        assertThrows(IllegalArgumentException.class, () -> loop.validate(Math.nextUp(0.002)));
    assertTrue(String.valueOf(error.getMessage()).contains("solref"), error.getMessage());
  }

  @Test
  void homeAnchorsMustMeetWithinOneMicrometer() {
    Pose home = closure().home();
    // Turning the rocker by e / length moves its end by e.
    FourBarLoopClosure within = closure(withRockerMoved(home, 0.9e-6));
    FourBarLoopClosure outside = closure(withRockerMoved(home, 1.1e-6));
    assertDoesNotThrow(() -> closure().validate(TIMESTEP));
    assertDoesNotThrow(() -> within.validate(TIMESTEP));
    IllegalArgumentException error =
        assertThrows(IllegalArgumentException.class, () -> outside.validate(TIMESTEP));
    assertTrue(String.valueOf(error.getMessage()).contains("gap"), error.getMessage());
  }

  private static Pose withRockerMoved(final Pose home, final double meters) {
    return new Pose(
        home.crankRadians(),
        home.couplerRadians(),
        home.rockerRadians() + meters / GEOMETRY.rockerMeters());
  }

  @Test
  void rejectsNamesAndValuesThatWouldBreakTheMjcf() {
    Pose home = closure().home();
    assertThrows(
        IllegalArgumentException.class,
        () -> new FourBarLoopClosure("a\"b", GEOMETRY, home, 0.004, 1.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> new FourBarLoopClosure("arm", GEOMETRY, home, -0.004, 1.0));
    assertThrows(
        IllegalArgumentException.class, () -> new Geometry(0.3, 0.0, 0.15, Double.NaN, 0.25));
  }

  @Test
  void simulatedLoopStaysClosedAcrossNinetyDegrees() {
    FourBarLoopClosure loop = closure();
    loop.validate(TIMESTEP);
    try (NativePhysicsBridge bridge = open()) {
      bridge.loadMjcf(scene(loop, loop.contactExcludesMjcf()));
      double worstGap = 0.0;
      int travelSteps = 1000;
      for (int i = 1; i <= travelSteps + 500; i++) {
        double target = TRAVEL * Math.min(1.0, (double) i / travelSteps);
        bridge.queueActuatorCommand(0, 3, target, 12.0);
        bridge.step(TIMESTEP);
        worstGap = Math.max(worstGap, loop.anchorErrorMeters(readPose(bridge, loop)));
        assertEquals(0, bridge.activeContactCount(), "Self-collision in step " + i);
      }
      Pose end = readPose(bridge, loop);
      assertEquals(START + TRAVEL, end.crankRadians(), 0.02);
      assertTrue(worstGap <= 1e-5, "The closing pin opened by " + worstGap + " m");
      Pose expected = FourBarLoopClosure.solve(GEOMETRY, end.crankRadians(), PinSide.LEFT);
      assertEquals(expected.couplerRadians(), end.couplerRadians(), 1e-3);
      assertEquals(expected.rockerRadians(), end.rockerRadians(), 1e-3);
    }
  }

  @Test
  void linksCollideAtThePinsWithoutTheExcludes() {
    FourBarLoopClosure loop = closure();
    String excludes = loop.contactExcludesMjcf();
    assertTrue(excludes.contains("body1=\"intake_coupler\" body2=\"intake_rocker\""));
    assertTrue(excludes.contains("body1=\"intake_crank\" body2=\"intake_rocker\""));
    try (NativePhysicsBridge bridge = open()) {
      bridge.loadMjcf(scene(loop, ""));
      bridge.step(TIMESTEP);
      assertTrue(bridge.activeContactCount() > 0, "The links should overlap at the closing pin");
      bridge.loadMjcf(scene(loop, excludes));
      bridge.step(TIMESTEP);
      assertEquals(0, bridge.activeContactCount());
    }
  }

  @Test
  void excludesCoverTheCrankWhenItCrossesTheRocker() {
    // Folded flat, the crank lies across the rocker, and the coupler is not in between.
    Geometry folded = new Geometry(0.10, 0.0, 0.20, 0.25, 0.20);
    FourBarLoopClosure loop =
        new FourBarLoopClosure(
            "fold", folded, FourBarLoopClosure.solve(folded, 0.5, PinSide.RIGHT), 0.004, 1.0);
    loop.validate(TIMESTEP);
    String all = loop.contactExcludesMjcf();
    String couplerOnly = all.substring(0, all.indexOf("/>") + 2);
    try (NativePhysicsBridge bridge = open()) {
      bridge.loadMjcf(scene(loop, couplerOnly));
      bridge.step(TIMESTEP);
      assertTrue(bridge.activeContactCount() > 0, "The crank should overlap the rocker");
      bridge.loadMjcf(scene(loop, all));
      bridge.step(TIMESTEP);
      assertEquals(0, bridge.activeContactCount());
    }
  }
}
