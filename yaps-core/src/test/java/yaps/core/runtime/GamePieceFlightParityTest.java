// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import yaps.core.aerodynamics.AerodynamicVector;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel;
import yaps.core.aerodynamics.ProjectileAerodynamicsModel.ProjectileFlightState;
import yaps.core.aerodynamics.ProjectileAerodynamicsPreset;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.sensors.AdvantageScopePoseBridge.TelemetryPose;

/** Compares arena ball flight in MuJoCo with the analytical aerodynamics model. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class GamePieceFlightParityTest {

  private static final double START_X = 3.0;
  private static final double START_Y = 1.0;
  private static final double START_Z = 2.0;
  private static final double SPEED_MPS = 10.0;
  private static final double LAUNCH_COMPONENT_MPS = SPEED_MPS * Math.sqrt(0.5);

  private static YapsWorld openArena() {
    return YapsWorld.createArena(
        RobotSimulationConfig.builder().build(),
        NativeLibraryTestSupport.requireMujoco(),
        1,
        1,
        ArenaTestScenes.RADIUS,
        ArenaTestScenes.MASS,
        List.of());
  }

  /** Flies a launched ball back down to its start height and returns the XY landing offset. */
  private static double[] land(final YapsWorld world) {
    TelemetryPose previous = world.gamePiecePoseBlueOrigin(0);
    for (int tick = 0; tick < 200; tick++) {
      world.stepRobotPeriod();
      TelemetryPose now = world.gamePiecePoseBlueOrigin(0);
      if (tick > 5 && now.zMeters() <= START_Z) {
        double f = (previous.zMeters() - START_Z) / (previous.zMeters() - now.zMeters());
        return new double[] {
          previous.xMeters() + f * (now.xMeters() - previous.xMeters()) - START_X,
          previous.yMeters() + f * (now.yMeters() - previous.yMeters()) - START_Y
        };
      }
      previous = now;
    }
    throw new AssertionError("ball never came down");
  }

  private static double[] arenaLanding(final double wy, final double wz) {
    try (YapsWorld world = openArena()) {
      world.launchGamePiece(
          0,
          START_X,
          START_Y,
          START_Z,
          LAUNCH_COMPONENT_MPS,
          0.0,
          LAUNCH_COMPONENT_MPS,
          0.0,
          wy,
          wz);
      return land(world);
    }
  }

  private static double modelRange(final double wy) {
    ProjectileAerodynamicsModel model =
        new ProjectileAerodynamicsModel(ProjectileAerodynamicsPreset.FUEL_SPHERE);
    ProjectileFlightState state =
        new ProjectileFlightState(
            new AerodynamicVector(0.0, 0.0, START_Z),
            new AerodynamicVector(LAUNCH_COMPONENT_MPS, 0.0, LAUNCH_COMPONENT_MPS),
            new AerodynamicVector(0.0, wy, 0.0));
    while (true) {
      ProjectileFlightState next = model.stepRk4(state, 0.001);
      double z = next.positionMeters().z();
      if (z <= START_Z && next.velocityMetersPerSecond().z() < 0.0) {
        double f = (state.positionMeters().z() - START_Z) / (state.positionMeters().z() - z);
        double x = state.positionMeters().x();
        return x + f * (next.positionMeters().x() - x);
      }
      state = next;
    }
  }

  @Test
  void rangeMatchesTheModelWithoutSpinAndWithBackspin() {
    for (double backspin : new double[] {0.0, 20.0, 40.0, 60.0, 75.0}) {
      double expected = modelRange(-backspin);
      double actual = arenaLanding(-backspin, 0.0)[0];
      assertEquals(expected, actual, 0.02 * expected, "backspin " + backspin + " rad/s");
    }
  }

  @Test
  void spinBendsTheFlightInTheWorldFrameDirection() {
    double straight = arenaLanding(0.0, 0.0)[0];
    assertTrue(arenaLanding(-60.0, 0.0)[0] > straight + 0.2, "backspin must add range");
    assertTrue(arenaLanding(60.0, 0.0)[0] < straight - 0.2, "topspin must cost range");
    // Lift acts along spin x velocity: +Z spin on a +X shot pushes the ball toward +Y.
    assertTrue(arenaLanding(0.0, 40.0)[1] > 0.2, "sidespin must curve the shot");
  }

  @Test
  void launchWithoutSpinEqualsZeroSpin() {
    try (YapsWorld world = openArena()) {
      world.launchGamePiece(
          0, START_X, START_Y, START_Z, LAUNCH_COMPONENT_MPS, 0.0, LAUNCH_COMPONENT_MPS);
      double[] plain = land(world);
      double[] zeroSpin = arenaLanding(0.0, 0.0);
      assertEquals(zeroSpin[0], plain[0], 0.0);
      assertEquals(zeroSpin[1], plain[1], 0.0);
    }
  }
}
