// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

/**
 * Physics invariants of the native MuJoCo kernel across resets.
 *
 * <p>Reloading the MJCF is the reset: it replaces the model and the simulation state and sets the
 * clock back to zero. The tests check that a reset world replays a free-body trajectory to within
 * {@value #POSE_TOLERANCE}, that a passive drop onto a floor never gains mechanical energy, and
 * that many step and reset cycles leave no native memory or state behind.
 */
final class YapsDeterministicResetAndEnergyTest {

  /** Largest difference allowed between two replays of the same start state. */
  private static final double POSE_TOLERANCE = 1.0e-12;

  private static final double STEP_SECONDS = 0.005;
  private static final double SUBSTEP_SECONDS = 0.001;
  private static final double GRAVITY =
      Math.abs(PhysicsKernelConfig.STANDARD_GRAVITY_METERS_PER_SECOND_SQUARED);

  private static final double BOX_MASS_KILOGRAMS = 2.0;
  private static final double BOX_HALF_X_METERS = 0.15;
  private static final double BOX_HALF_Y_METERS = 0.10;
  private static final double BOX_HALF_Z_METERS = 0.05;
  private static final double SPHERE_MASS_KILOGRAMS = 1.0;
  private static final double SPHERE_RADIUS_METERS = 0.1;
  private static final double SPHERE_DROP_HEIGHT_METERS = 1.0;

  /** Start velocity of the box: world-frame linear (m/s) and angular (rad/s) velocity. */
  private static final double[] BOX_START_VELOCITY = {1.2, -0.4, 0.5, 3.0, -2.0, 6.0};

  private static final String TUMBLING_BOX_MJCF =
      """
      <mujoco model="tumbling_box">
        <worldbody>
          <geom name="floor" type="plane" size="10 10 0.1"/>
          <body name="box" pos="0 0 0.6" euler="35 20 10">
            <freejoint/>
            <geom type="box" size="0.15 0.10 0.05" mass="2.0"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static final String DROPPED_SPHERE_MJCF =
      """
      <mujoco model="dropped_sphere">
        <worldbody>
          <geom name="floor" type="plane" size="10 10 0.1"/>
          <body name="sphere" pos="0 0 1.0">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1.0"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  /** MuJoCo arena of the memory-probe scene, in bytes. A leaked {@code mjData} is at least this. */
  private static final long PROBE_ARENA_BYTES = 128L << 20;

  /**
   * A scene whose native footprint is large enough to see in the process size: a 128 MiB {@code
   * mjData} arena, and a 1536 x 1536 height field that puts about 9 MiB into {@code mjModel}.
   */
  private static final String MEMORY_PROBE_MJCF =
      """
      <mujoco model="memory_probe">
        <size memory="128M"/>
        <asset>
          <hfield name="terrain" nrow="1536" ncol="1536" size="1 1 0.1 0.1"/>
        </asset>
        <worldbody>
          <geom name="floor" type="plane" size="10 10 0.1"/>
          <geom name="terrain" type="hfield" hfield="terrain" pos="50 50 0"
                contype="0" conaffinity="0"/>
          <body name="sphere" pos="0 0 0.5">
            <freejoint/>
            <geom type="sphere" size="0.1" mass="1.0"/>
          </body>
        </worldbody>
      </mujoco>
      """;

  private static final Path PROC_STATUS = Path.of("/proc/self/status");

  private static NativePhysicsBridge openBridge(final Path library) {
    return NativePhysicsBridge.open(
        library, new PhysicsKernelConfig().withSubstepSeconds(SUBSTEP_SECONDS).withMaxBodies(8));
  }

  /** Puts the box into its start state. Call right after loading {@link #TUMBLING_BOX_MJCF}. */
  private static void setBoxStartVelocity(final NativePhysicsBridge bridge) {
    bridge.setBodyVelocity(
        0,
        BOX_START_VELOCITY[0],
        BOX_START_VELOCITY[1],
        BOX_START_VELOCITY[2],
        BOX_START_VELOCITY[3],
        BOX_START_VELOCITY[4],
        BOX_START_VELOCITY[5]);
  }

  /**
   * Loads the tumbling box, which also resets the world, and records its state after every step.
   *
   * @return one {@link NativePhysicsBridge#BODY_STATE_VALUES}-long state per step
   */
  private static double[][] recordBoxTrajectory(final NativePhysicsBridge bridge, final int steps) {
    bridge.loadMjcf(TUMBLING_BOX_MJCF);
    assertEquals(0.0, bridge.simulatedTimeSeconds(), "A reset must set the clock back to zero");
    assertEquals(0L, bridge.totalSubstepsExecuted(), "A reset must clear the substep count");
    setBoxStartVelocity(bridge);

    final double[][] trajectory = new double[steps][NativePhysicsBridge.BODY_STATE_VALUES];
    boolean touchedFloor = false;
    for (int step = 0; step < steps; step++) {
      bridge.step(STEP_SECONDS);
      bridge.copyBodyState(0, trajectory[step]);
      touchedFloor |= bridge.activeContactCount() > 0;
    }
    assertTrue(touchedFloor, "The trajectory must include floor contacts to test the solver");
    return trajectory;
  }

  private static void assertSameTrajectory(
      final double[][] expected, final double[][] actual, final String label) {
    assertEquals(expected.length, actual.length, label + ": step count");
    for (int step = 0; step < expected.length; step++) {
      for (int k = 0; k < NativePhysicsBridge.BODY_STATE_VALUES; k++) {
        final double difference = Math.abs(expected[step][k] - actual[step][k]);
        if (!(difference <= POSE_TOLERANCE)) {
          fail(
              String.format(
                  "%s: state value %d differs by %.3e after step %d (%s vs %s)",
                  label,
                  k,
                  difference,
                  step + 1,
                  Double.toString(expected[step][k]),
                  Double.toString(actual[step][k])));
        }
      }
    }
  }

  /**
   * Total mechanical energy of a free body whose origin is its center of mass.
   *
   * @param state body state in {@link NativePhysicsBridge#copyBodyState} order
   * @param massKilograms body mass in kilograms
   * @param principalInertia body-frame principal moments of inertia in kg*m^2
   * @return gravitational potential plus translational and rotational kinetic energy in joules
   */
  private static double mechanicalEnergy(
      final double[] state, final double massKilograms, final double[] principalInertia) {
    final double qw = state[3];
    final double qx = state[4];
    final double qy = state[5];
    final double qz = state[6];
    final double wx = state[10];
    final double wy = state[11];
    final double wz = state[12];
    // Rotates the world-frame spin into the body frame: omega_body = R^T * omega_world.
    final double bodyX =
        (1 - 2 * (qy * qy + qz * qz)) * wx
            + 2 * (qx * qy + qw * qz) * wy
            + 2 * (qx * qz - qw * qy) * wz;
    final double bodyY =
        2 * (qx * qy - qw * qz) * wx
            + (1 - 2 * (qx * qx + qz * qz)) * wy
            + 2 * (qy * qz + qw * qx) * wz;
    final double bodyZ =
        2 * (qx * qz + qw * qy) * wx
            + 2 * (qy * qz - qw * qx) * wy
            + (1 - 2 * (qx * qx + qy * qy)) * wz;
    final double speedSquared = state[7] * state[7] + state[8] * state[8] + state[9] * state[9];
    final double rotational =
        0.5
            * (principalInertia[0] * bodyX * bodyX
                + principalInertia[1] * bodyY * bodyY
                + principalInertia[2] * bodyZ * bodyZ);
    return massKilograms * GRAVITY * state[2] + 0.5 * massKilograms * speedSquared + rotational;
  }

  private static double[] boxInertia() {
    final double third = BOX_MASS_KILOGRAMS / 3.0;
    final double xx = BOX_HALF_X_METERS * BOX_HALF_X_METERS;
    final double yy = BOX_HALF_Y_METERS * BOX_HALF_Y_METERS;
    final double zz = BOX_HALF_Z_METERS * BOX_HALF_Z_METERS;
    return new double[] {third * (yy + zz), third * (xx + zz), third * (xx + yy)};
  }

  private static double[] sphereInertia() {
    final double moment = 0.4 * SPHERE_MASS_KILOGRAMS * SPHERE_RADIUS_METERS * SPHERE_RADIUS_METERS;
    return new double[] {moment, moment, moment};
  }

  /** Energy history of a passive fall, with the first entry taken before the first step. */
  private static final class EnergyTrace {
    private final double[] joules;
    private final double[] finalState;
    private final int contactSteps;

    EnergyTrace(final double[] joules, final double[] finalState, final int contactSteps) {
      this.joules = joules.clone();
      this.finalState = finalState.clone();
      this.contactSteps = contactSteps;
    }

    double[] finalState() {
      return finalState.clone();
    }

    int contactSteps() {
      return contactSteps;
    }

    double initial() {
      return joules[0];
    }

    double peakAfterStart() {
      double peak = Double.NEGATIVE_INFINITY;
      for (int i = 1; i < joules.length; i++) {
        peak = Math.max(peak, joules[i]);
      }
      return peak;
    }

    double last() {
      return joules[joules.length - 1];
    }
  }

  private static EnergyTrace recordEnergy(
      final NativePhysicsBridge bridge,
      final double massKilograms,
      final double[] principalInertia,
      final int steps) {
    final double[] state = new double[NativePhysicsBridge.BODY_STATE_VALUES];
    final double[] joules = new double[steps + 1];
    bridge.copyBodyState(0, state);
    joules[0] = mechanicalEnergy(state, massKilograms, principalInertia);
    int contactSteps = 0;
    for (int step = 1; step <= steps; step++) {
      bridge.step(STEP_SECONDS);
      bridge.copyBodyState(0, state);
      for (final double value : state) {
        assertTrue(Double.isFinite(value), "Body state became non-finite after step " + step);
      }
      joules[step] = mechanicalEnergy(state, massKilograms, principalInertia);
      if (bridge.activeContactCount() > 0) {
        contactSteps++;
      }
    }
    assertEquals(0, bridge.contactBufferFullWarnings(), "Dropped contacts would hide energy");
    assertEquals(0, bridge.constraintBufferFullWarnings(), "Dropped constraints would hide energy");
    return new EnergyTrace(joules, state, contactSteps);
  }

  /** Reads the virtual size of this process from {@code /proc/self/status}, in bytes. */
  private static long virtualMemoryBytes() throws IOException {
    for (final String line : Files.readAllLines(PROC_STATUS)) {
      if (line.startsWith("VmSize:")) {
        final String kibibytes = line.substring("VmSize:".length()).replace("kB", "").trim();
        return Long.parseLong(kibibytes) * 1024L;
      }
    }
    throw new IllegalStateException("No VmSize line in " + PROC_STATUS);
  }

  private static void runProbeCycle(final Path library) {
    try (NativePhysicsBridge bridge = openBridge(library)) {
      bridge.loadMjcf(MEMORY_PROBE_MJCF);
      bridge.step(0.05);
      // Resetting in place frees the previous model and state inside the same native world.
      bridge.loadMjcf(MEMORY_PROBE_MJCF);
      bridge.step(0.05);
    }
  }

  @Test
  void resetWorldReplaysFreeBodyTrajectoryWithinOnePicometer() {
    final Path library = NativeLibraryTestSupport.requireMujoco();
    final int steps = 400; // 2 s: airborne tumble, floor impacts, sliding and settling.

    final double[][] firstRun;
    final double[][] afterInPlaceReset;
    try (NativePhysicsBridge bridge = openBridge(library)) {
      firstRun = recordBoxTrajectory(bridge, steps);
      afterInPlaceReset = recordBoxTrajectory(bridge, steps);
    }
    final double[][] inFreshWorld;
    try (NativePhysicsBridge bridge = openBridge(library)) {
      inFreshWorld = recordBoxTrajectory(bridge, steps);
    }

    final double[] start = firstRun[0];
    final double[] end = firstRun[steps - 1];
    final double travelled = Math.hypot(end[0] - start[0], end[1] - start[1]);
    assertTrue(travelled > 0.1, "The box must actually move, but travelled " + travelled + " m");

    assertSameTrajectory(firstRun, afterInPlaceReset, "Reset by reloading the MJCF");
    assertSameTrajectory(firstRun, inFreshWorld, "Fresh native world");
  }

  @Test
  void passiveSphereDropNeverGainsEnergyAndSettlesOnTheFloor() {
    final Path library = NativeLibraryTestSupport.requireMujoco();
    final EnergyTrace trace;
    try (NativePhysicsBridge bridge = openBridge(library)) {
      bridge.loadMjcf(DROPPED_SPHERE_MJCF);
      trace = recordEnergy(bridge, SPHERE_MASS_KILOGRAMS, sphereInertia(), 800);
    }

    final double startEnergy = SPHERE_MASS_KILOGRAMS * GRAVITY * SPHERE_DROP_HEIGHT_METERS;
    assertEquals(startEnergy, trace.initial(), 1e-12, "Energy before the first step");
    assertTrue(trace.contactSteps() > 0, "The sphere must reach the floor");

    // Semi-implicit Euler loses m*g^2*h^2/2 per substep in free fall; contacts only dissipate.
    final double allowedGain = 1e-6 * startEnergy;
    assertTrue(
        trace.peakAfterStart() <= startEnergy + allowedGain,
        () ->
            String.format(
                "Energy rose from %.9f J to %.9f J", startEnergy, trace.peakAfterStart()));

    // At rest on the floor only the potential energy of the center at one radius is left.
    final double[] rest = trace.finalState();
    final double restEnergy = SPHERE_MASS_KILOGRAMS * GRAVITY * SPHERE_RADIUS_METERS;
    assertEquals(SPHERE_RADIUS_METERS, rest[2], 5e-3, "Resting height of the sphere center");
    assertEquals(restEnergy, trace.last(), 0.01 * restEnergy, "Energy at rest");
  }

  @Test
  void tumblingBoxDropNeverGainsEnergyAndComesToRest() {
    final Path library = NativeLibraryTestSupport.requireMujoco();
    final double[] inertia = boxInertia();
    final EnergyTrace trace;
    try (NativePhysicsBridge bridge = openBridge(library)) {
      bridge.loadMjcf(TUMBLING_BOX_MJCF);
      setBoxStartVelocity(bridge);
      trace = recordEnergy(bridge, BOX_MASS_KILOGRAMS, inertia, 800);
    }

    assertTrue(trace.contactSteps() > 0, "The box must reach the floor");
    final double startEnergy = trace.initial();
    final double allowedGain = 1e-3 * startEnergy;
    assertTrue(
        trace.peakAfterStart() <= startEnergy + allowedGain,
        () ->
            String.format(
                "Energy rose from %.6f J to %.6f J", startEnergy, trace.peakAfterStart()));

    // Resting flat on its largest face puts the center one half-height above the floor.
    final double[] rest = trace.finalState();
    final double restEnergy = BOX_MASS_KILOGRAMS * GRAVITY * BOX_HALF_Z_METERS;
    final double restSpeed = Math.sqrt(rest[7] * rest[7] + rest[8] * rest[8] + rest[9] * rest[9]);
    assertTrue(restSpeed < 1e-2, "The box must come to rest, but moves at " + restSpeed + " m/s");
    assertEquals(BOX_HALF_Z_METERS, rest[2], 5e-3, "Resting height of the box center");
    assertEquals(restEnergy, trace.last(), 0.02 * restEnergy, "Energy at rest");
  }

  @Test
  void repeatedStepResetCyclesLeaveNoStateBehind() {
    final Path library = NativeLibraryTestSupport.requireMujoco();
    final int cycles = 100;
    final int stepsPerCycle = 120; // 0.6 s, which includes the first floor impacts.

    final double[][] reference;
    try (NativePhysicsBridge bridge = openBridge(library)) {
      reference = recordBoxTrajectory(bridge, stepsPerCycle);
    }

    for (int cycle = 0; cycle < cycles; cycle++) {
      final NativePhysicsBridge bridge = openBridge(library);
      try {
        // Two resets per world: the first reuses nothing, the second replaces a used model.
        assertSameTrajectory(
            reference, recordBoxTrajectory(bridge, stepsPerCycle), "Cycle " + cycle + ", load 1");
        assertSameTrajectory(
            reference, recordBoxTrajectory(bridge, stepsPerCycle), "Cycle " + cycle + ", load 2");
      } finally {
        bridge.close();
      }
      assertThrows(IllegalStateException.class, () -> bridge.step(STEP_SECONDS));
      assertThrows(IllegalStateException.class, () -> bridge.loadMjcf(TUMBLING_BOX_MJCF));
    }
  }

  @Test
  void repeatedStepResetCyclesDoNotGrowNativeMemory() throws IOException {
    final Path library = NativeLibraryTestSupport.requireMujoco();
    Assumptions.assumeTrue(
        Files.isReadable(PROC_STATUS), "Process size is only measured through /proc");

    // Warms up the library loader, MuJoCo's allocator pools and the JIT-compiled bridge code.
    for (int i = 0; i < 4; i++) {
      runProbeCycle(library);
    }
    final long baseline = virtualMemoryBytes();

    // Proves that the probe sees leaked native state: worlds that stay open must show up.
    final int heldWorlds = 3;
    final List<NativePhysicsBridge> held = new ArrayList<>();
    final long withHeldWorlds;
    try {
      for (int i = 0; i < heldWorlds; i++) {
        final NativePhysicsBridge bridge = openBridge(library);
        held.add(bridge);
        bridge.loadMjcf(MEMORY_PROBE_MJCF);
      }
      withHeldWorlds = virtualMemoryBytes();
    } finally {
      held.forEach(NativePhysicsBridge::close);
    }
    final long heldGrowth = withHeldWorlds - baseline;
    assertTrue(
        heldGrowth >= heldWorlds * PROBE_ARENA_BYTES * 9 / 10,
        () -> "Open worlds grew the process by only " + (heldGrowth >> 20) + " MiB");

    // 24 worlds with two loads each: 48 model and state allocations, 24 world allocations.
    final int cycles = 24;
    for (int i = 0; i < cycles; i++) {
      runProbeCycle(library);
    }
    final long growth = virtualMemoryBytes() - baseline;
    // One leaked arena per cycle would be 3 GiB, one leaked model per load about 430 MiB.
    assertTrue(
        growth < PROBE_ARENA_BYTES,
        () ->
            String.format(
                "%d step/reset cycles grew the process by %d MiB (open worlds: %d MiB)",
                cycles, growth >> 20, heldGrowth >> 20));
  }
}
