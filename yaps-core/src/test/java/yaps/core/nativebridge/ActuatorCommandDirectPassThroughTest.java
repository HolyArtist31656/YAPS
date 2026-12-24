// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import yaps.core.config.SimulationWorldConfig;

/**
 * Protects the contract imported robot models rely on: {@link
 * NativePhysicsBridge#queueActuatorCommand} writes its value to MuJoCo {@code data->ctrl} without
 * scaling, clamping or unit conversion, whatever the control mode and bus voltage are.
 *
 * <p>Each actuator pushes its own slider along X. From rest at zero, one Euler step gives {@code
 * velocity = gain * ctrl / mass * dt}, so the joint velocity reveals the value of {@code ctrl}.
 */
@SuppressWarnings("deprecation") // Also covers the older names.
final class ActuatorCommandDirectPassThroughTest {

  private static final double STEP_SECONDS = 0.001;
  private static final double MASS_KILOGRAMS = 2.0;

  /** Actuator gains of the scene below, in actuator order. */
  private static final double[] GAINS = {1.0, 3.0, 50.0, 4.0};

  private static final String SCENE =
      """
      <mujoco model="pass_through">
        <option integrator="Euler" gravity="0 0 0"/>
        <default>
          <joint type="slide" axis="1 0 0"/>
          <geom type="sphere" size="0.1" mass="2" contype="0" conaffinity="0"/>
        </default>
        <worldbody>
          <body pos="0 0 1"><joint name="motor_joint"/><geom/></body>
          <body pos="0 1 1"><joint name="general_joint"/><geom/></body>
          <body pos="0 2 1"><joint name="position_joint"/><geom/></body>
          <body pos="0 3 1"><joint name="velocity_joint"/><geom/></body>
        </worldbody>
        <actuator>
          <motor name="motor" joint="motor_joint"/>
          <general name="general" joint="general_joint" gainprm="3"/>
          <position name="position" joint="position_joint" kp="50"/>
          <velocity name="velocity" joint="velocity_joint" kv="4"/>
        </actuator>
      </mujoco>
      """;

  private static final double[] COMMANDS = {
    1.0, -1.0, 0.0, 0.125, -1.0 / 3.0, 1.0e-6, 12.0, -13.5, 480.25, -250_000.0
  };

  private static NativePhysicsBridge open(final Path library) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            library, SimulationWorldConfig.builder().withSubstepSeconds(STEP_SECONDS).build());
    bridge.loadMjcf(SCENE);
    return bridge;
  }

  /** Returns the control value that explains the velocity after one step from rest. */
  private static double appliedControl(final NativePhysicsBridge bridge, final int actuator) {
    return bridge.jointVelocity(actuator) * MASS_KILOGRAMS / (GAINS[actuator] * STEP_SECONDS);
  }

  private static void assertControl(
      final double expected, final double actual, final String message) {
    assertEquals(expected, actual, 1.0e-12 * Math.abs(expected), message);
  }

  @Test
  void everyActuatorTypeReceivesTheQueuedValueForAllModesAndBusVoltages() {
    Path library = NativeLibraryTestSupport.requireMujoco();
    for (int controlMode : new int[] {0, 1, 2, 3, 99, -1}) {
      for (double busVolts : new double[] {0.0, 6.8, 12.0, 13.2}) {
        for (int first = 0; first < COMMANDS.length; first++) {
          try (NativePhysicsBridge bridge = open(library)) {
            assertEquals(
                List.of("motor", "general", "position", "velocity"), bridge.actuatorNames());
            for (int actuator = 0; actuator < GAINS.length; actuator++) {
              double command = COMMANDS[(first + actuator) % COMMANDS.length];
              bridge.queueActuatorCommand(actuator, controlMode, command, busVolts);
            }
            bridge.step(STEP_SECONDS);
            for (int actuator = 0; actuator < GAINS.length; actuator++) {
              assertControl(
                  COMMANDS[(first + actuator) % COMMANDS.length],
                  appliedControl(bridge, actuator),
                  "actuator " + actuator + ", mode " + controlMode + ", bus " + busVolts);
            }
          }
        }
      }
    }
  }

  @Test
  void commandsReachTheirActuatorIdInAnyQueueOrder() {
    try (NativePhysicsBridge bridge = open(NativeLibraryTestSupport.requireMujoco())) {
      bridge.queueActuatorCommand(3, 0, -7.5, 12.0);
      bridge.queueActuatorCommand(0, 0, 2.25, 12.0);
      bridge.step(STEP_SECONDS);
      assertControl(2.25, appliedControl(bridge, 0), "motor");
      assertEquals(0.0, appliedControl(bridge, 1), "general was not commanded");
      assertEquals(0.0, appliedControl(bridge, 2), "position was not commanded");
      assertControl(-7.5, appliedControl(bridge, 3), "velocity");
    }
  }

  @Test
  void valueHoldsUntilTheNextCommandReplacesIt() {
    try (NativePhysicsBridge bridge = open(NativeLibraryTestSupport.requireMujoco())) {
      bridge.queueActuatorCommand(0, 0, 40.0, 12.0);
      bridge.step(STEP_SECONDS);
      double afterOne = bridge.jointVelocity(0);
      bridge.step(STEP_SECONDS);
      assertEquals(2.0 * afterOne, bridge.jointVelocity(0), 1.0e-12);

      bridge.queueActuatorCommand(0, 0, 0.0, 12.0);
      bridge.step(STEP_SECONDS);
      assertEquals(2.0 * afterOne, bridge.jointVelocity(0), 1.0e-12);
    }
  }

  /** An ID outside the model is dropped. It must not throw, and must not reach another actuator. */
  @Test
  void anIdOutsideTheModelIsIgnoredWithoutAnException() {
    try (NativePhysicsBridge bridge = open(NativeLibraryTestSupport.requireMujoco())) {
      for (int actuatorId : new int[] {GAINS.length, 99, -1, Integer.MIN_VALUE}) {
        bridge.queueActuatorCommand(actuatorId, 0, 5.0, 12.0);
      }
      bridge.queueActuatorCommand(0, 0, 2.25, 12.0);
      bridge.step(STEP_SECONDS);
      assertControl(2.25, appliedControl(bridge, 0), "motor");
      for (int actuator = 1; actuator < GAINS.length; actuator++) {
        assertEquals(0.0, appliedControl(bridge, actuator), "actuator " + actuator);
      }
    }
  }
}
