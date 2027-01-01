// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.Test;
import yaps.core.electrical.BrushlessMotorPreset;
import yaps.core.electrical.BrushlessMotorThermalModel;
import yaps.core.electrical.MotorElectricalState;
import yaps.core.gamepiece.CompliantIntakeRollerModel;
import yaps.core.gamepiece.CompliantIntakeRollerModel.RollerContactResult;
import yaps.core.gamepiece.UnilateralClimberCableModel;
import yaps.core.gamepiece.UnilateralClimberCableModel.CableTensionResult;
import yaps.core.nativebridge.NativeLibraryTestSupport;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;

/**
 * Saturation contract of the actuators that drive YAPS joints.
 *
 * <ul>
 *   <li>A motor torque command never produces more than the configured limit, in either direction.
 *   <li>A zero command on a motor at rest gives exactly zero torque, so the joint never drifts.
 *   <li>Step commands up to {@link Double#MAX_VALUE} never produce NaN or infinite outputs.
 * </ul>
 *
 * <p>The Java models ({@link BrushlessMotorThermalModel}, {@link UnilateralClimberCableModel},
 * {@link CompliantIntakeRollerModel}) always run. The MuJoCo tests check {@code ctrlrange} and
 * {@code forcerange} of MJCF actuators and are skipped when {@code yaps_native} is not built with
 * MuJoCo.
 */
final class YapsActuatorTorqueSaturationTest {

  private static final double STEP_SECONDS = 0.001;
  private static final double BUS_VOLTS = 12.0;
  private static final double AMBIENT_CELSIUS = 25.0;

  /** Relative tolerance for a value that must sit exactly on a bound. */
  private static final double ON_BOUND = 1.0e-12;

  /** Supply limit high enough that it never binds, so only the stator limit shapes torque. */
  private static final double UNBINDING_SUPPLY_AMPS = 10_000.0;

  /** Reflected inertia of a small mechanism on the motor shaft, in kg*m^2. */
  private static final double ROTOR_INERTIA = 0.002;

  private static final List<BrushlessMotorPreset> MOTORS =
      List.of(
          BrushlessMotorPreset.KRAKEN_X60_FOC,
          BrushlessMotorPreset.KRAKEN_X44_FOC,
          BrushlessMotorPreset.MINION,
          BrushlessMotorPreset.NEO_VORTEX,
          BrushlessMotorPreset.NEO,
          BrushlessMotorPreset.FALCON_500_FOC);

  /** Stator limits below the stall current of every motor above, in amps. */
  private static final double[] STATOR_LIMITS = {20.0, 40.0, 80.0};

  private static final double[] EXTREME_COMMANDS = {
    Double.MAX_VALUE,
    -Double.MAX_VALUE,
    1.0e300,
    -1.0e300,
    1.0e12,
    -1.0e12,
    Double.MIN_VALUE,
    -Double.MIN_VALUE,
    0.0,
    -0.0,
  };

  private static final double[] BUS_VOLTAGES = {12.0, 6.8, 0.0, 16.0};

  private static final double SLIDER_MASS_KILOGRAMS = 2.0;

  /**
   * Three sliders along X. MuJoCo zeroes every control if one is beyond {@code mjMAXVAL} (1e10), so
   * the extreme MuJoCo commands stay at 1e9.
   */
  private static final String RANGED_SCENE =
      """
      <mujoco model="torque_saturation">
        <option integrator="Euler" gravity="0 0 0"/>
        <default>
          <joint type="slide" axis="1 0 0"/>
          <geom type="sphere" size="0.1" mass="2" contype="0" conaffinity="0"/>
        </default>
        <worldbody>
          <body pos="0 0 1"><joint name="ctrl_joint"/><geom/></body>
          <body pos="0 1 1"><joint name="force_joint"/><geom/></body>
          <body pos="0 2 1"><joint name="position_joint"/><geom/></body>
        </worldbody>
        <actuator>
          <motor name="ctrl_limited" joint="ctrl_joint" ctrllimited="true" ctrlrange="-2 2"/>
          <motor name="force_limited" joint="force_joint"
                 forcelimited="true" forcerange="-5 3"/>
          <position name="position_force_limited" joint="position_joint" kp="50"
                    forcelimited="true" forcerange="-4 6"/>
        </actuator>
      </mujoco>
      """;

  /** Lower force bound of each MuJoCo actuator, in newtons. */
  private static final double[] MUJOCO_MIN_FORCE = {-2.0, -5.0, -4.0};

  /** Upper force bound of each MuJoCo actuator, in newtons. */
  private static final double[] MUJOCO_MAX_FORCE = {2.0, 3.0, 6.0};

  /** Force per unit of control of each MuJoCo actuator, with the slider at zero. */
  private static final double[] MUJOCO_GAIN = {1.0, 1.0, 50.0};

  private static final double[] MUJOCO_COMMANDS = {
    1.0e9, -1.0e9, 1.0e4, -1.0e4, 10.0, -10.0, 0.05, -0.05, 0.0
  };

  /** Control modes of {@link BrushlessMotorThermalModel}. */
  private enum Mode {
    VOLTAGE,
    TORQUE_CURRENT_FOC
  }

  // ---------------------------------------------------------------------------------------------
  // Brushless motor: clamping at the configured bounds
  // ---------------------------------------------------------------------------------------------

  @Test
  void focCurrentCommandSaturatesExactlyAtTheConfiguredStatorLimitInBothDirections() {
    MotorElectricalState state = new MotorElectricalState();
    for (BrushlessMotorPreset preset : MOTORS) {
      double kt = preset.torqueConstantNmPerAmp();
      for (double limit : STATOR_LIMITS) {
        for (double command :
            new double[] {limit * (1.0 + 1.0e-9), 2.0 * limit, 1.0e6, 1.0e300, Double.MAX_VALUE}) {
          for (double sign : new double[] {1.0, -1.0}) {
            motor(preset, limit, UNBINDING_SUPPLY_AMPS)
                .stepTorqueCurrentFoc(sign * command, BUS_VOLTS, 0.0, STEP_SECONDS, state);
            String where = preset.name() + " limit " + limit + " command " + sign * command;
            assertOnBound(sign * limit, state.statorCurrentAmps(), where);
            assertOnBound(sign * kt * limit, state.shaftTorqueNm(), where);
          }
        }
      }
    }
  }

  @Test
  void focCurrentCommandInsideTheLimitIsNotClamped() {
    MotorElectricalState state = new MotorElectricalState();
    for (BrushlessMotorPreset preset : MOTORS) {
      double kt = preset.torqueConstantNmPerAmp();
      for (double limit : STATOR_LIMITS) {
        for (double fraction : new double[] {-1.0, -0.5, -1.0e-3, 1.0e-3, 0.5, 1.0}) {
          double command = fraction * limit;
          motor(preset, limit, UNBINDING_SUPPLY_AMPS)
              .stepTorqueCurrentFoc(command, BUS_VOLTS, 0.0, STEP_SECONDS, state);
          String where = preset.name() + " limit " + limit + " command " + command;
          assertOnBound(command, state.statorCurrentAmps(), where);
          assertOnBound(kt * command, state.shaftTorqueNm(), where);
        }
      }
    }
  }

  /** With a stator limit above stall current, the bus voltage is the bound: stall torque. */
  @Test
  void voltageCommandBeyondTheBusSaturatesAtStallTorque() {
    MotorElectricalState state = new MotorElectricalState();
    for (BrushlessMotorPreset preset : MOTORS) {
      double aboveStall = 2.0 * preset.stallCurrentAmps();
      for (double command : new double[] {12.0001, 24.0, 1.0e6, 1.0e300, Double.MAX_VALUE}) {
        for (double sign : new double[] {1.0, -1.0}) {
          motor(preset, aboveStall, UNBINDING_SUPPLY_AMPS)
              .stepVoltage(sign * command, BUS_VOLTS, 0.0, STEP_SECONDS, state);
          String where = preset.name() + " command " + sign * command + " V";
          assertOnBound(sign * BUS_VOLTS, state.appliedVoltageVolts(), where);
          assertOnBound(sign * preset.stallTorqueNm(), state.shaftTorqueNm(), where);
        }
      }
    }
  }

  /** With a stator limit below stall current, the stator limit wins over the voltage command. */
  @Test
  void voltageCommandBeyondTheBusSaturatesAtTheStatorLimit() {
    MotorElectricalState state = new MotorElectricalState();
    for (BrushlessMotorPreset preset : MOTORS) {
      double kt = preset.torqueConstantNmPerAmp();
      for (double limit : STATOR_LIMITS) {
        for (double sign : new double[] {1.0, -1.0}) {
          motor(preset, limit, UNBINDING_SUPPLY_AMPS)
              .stepVoltage(sign * Double.MAX_VALUE, BUS_VOLTS, 0.0, STEP_SECONDS, state);
          String where = preset.name() + " limit " + limit + " sign " + sign;
          assertOnBound(sign * limit, state.statorCurrentAmps(), where);
          assertOnBound(sign * kt * limit, state.shaftTorqueNm(), where);
          assertTrue(Math.abs(state.appliedVoltageVolts()) <= BUS_VOLTS, where);
        }
      }
    }
  }

  /**
   * Over the whole operating envelope, including a back-driven rotor at three times free speed and
   * a browned-out bus, torque never exceeds the stator limit plus the free-running drag.
   */
  @Test
  void torqueStaysInsideTheStatorLimitAcrossTheOperatingEnvelope() {
    MotorElectricalState state = new MotorElectricalState();
    for (BrushlessMotorPreset preset : MOTORS) {
      double freeSpeed = preset.freeSpeedRadPerSec();
      for (double limit : STATOR_LIMITS) {
        for (Mode mode : Mode.values()) {
          for (double command : EXTREME_COMMANDS) {
            for (double bus : BUS_VOLTAGES) {
              for (double speedFraction : new double[] {0.0, 0.5, 1.0, 3.0, -0.5, -1.0, -3.0}) {
                double velocity = speedFraction * freeSpeed;
                step(motor(preset, limit, 60.0), mode, command, bus, velocity, state);
                assertInsideEnvelope(
                    preset,
                    limit,
                    bus,
                    state,
                    preset.name()
                        + " "
                        + mode
                        + " limit "
                        + limit
                        + " command "
                        + command
                        + " bus "
                        + bus
                        + " speed "
                        + velocity);
              }
            }
          }
        }
      }
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Brushless motor: zero-command rest stability
  // ---------------------------------------------------------------------------------------------

  /** Ten seconds of zero command on a mechanism at rest: no torque, no heat, no drift. */
  @Test
  void zeroCommandAtRestStaysExactlyAtRest() {
    MotorElectricalState state = new MotorElectricalState();
    for (BrushlessMotorPreset preset : MOTORS) {
      for (Mode mode : Mode.values()) {
        for (double zero : new double[] {0.0, -0.0}) {
          BrushlessMotorThermalModel motor = motor(preset, 40.0, 60.0);
          double position = 0.0;
          double velocity = 0.0;
          for (int tick = 0; tick < 10_000; tick++) {
            step(motor, mode, zero, BUS_VOLTS, velocity, state);
            velocity += state.shaftTorqueNm() / ROTOR_INERTIA * STEP_SECONDS;
            position += velocity * STEP_SECONDS;
          }
          String where = preset.name() + " " + mode + " command " + zero;
          assertEquals(0.0, state.shaftTorqueNm(), 0.0, where);
          assertEquals(0.0, state.statorCurrentAmps(), 0.0, where);
          assertEquals(0.0, state.appliedVoltageVolts(), 0.0, where);
          assertEquals(0.0, velocity, 0.0, where);
          assertEquals(0.0, position, 0.0, where);
          assertEquals(AMBIENT_CELSIUS, state.windingTemperatureCelsius(), 0.0, where);
          assertEquals(AMBIENT_CELSIUS, state.housingTemperatureCelsius(), 0.0, where);
          assertFalse(state.isThermallyDerated(), where);
        }
      }
    }
  }

  /**
   * A zero-volt command brakes a mechanism spinning at free speed. It must come to rest and stay
   * there: once stopped, the speed stays within one step of free-running drag and never grows.
   */
  @Test
  void zeroVoltageCommandBrakesASpinningMechanismToRestWithoutGrowth() {
    MotorElectricalState state = new MotorElectricalState();
    for (BrushlessMotorPreset preset : MOTORS) {
      BrushlessMotorThermalModel motor = motor(preset, 40.0, 60.0);
      double initial = preset.freeSpeedRadPerSec();
      double dragStep =
          preset.torqueConstantNmPerAmp() * preset.freeCurrentAmps() / ROTOR_INERTIA * STEP_SECONDS;
      double velocity = initial;
      double largestInLastSecond = 0.0;
      for (int tick = 0; tick < 8_000; tick++) {
        motor.stepVoltage(0.0, BUS_VOLTS, velocity, STEP_SECONDS, state);
        velocity += state.shaftTorqueNm() / ROTOR_INERTIA * STEP_SECONDS;
        assertTrue(Double.isFinite(velocity), preset.name() + " tick " + tick);
        assertTrue(Math.abs(velocity) <= initial, preset.name() + " sped up at tick " + tick);
        if (tick >= 7_000) {
          largestInLastSecond = Math.max(largestInLastSecond, Math.abs(velocity));
        }
      }
      assertTrue(
          largestInLastSecond <= dragStep * (1.0 + 1.0e-9),
          preset.name() + " still moving at " + largestInLastSecond + " rad/s");
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Brushless motor: no NaN under extreme step inputs
  // ---------------------------------------------------------------------------------------------

  /**
   * Twenty seconds of step commands that jump between the extremes, with a moving mechanism, a
   * changing bus voltage and, at the 150 A limit, thermal derating. Every output stays finite and
   * inside the envelope.
   */
  @Test
  void extremeStepCommandsNeverProduceNanOrInfiniteOutputs() {
    MotorElectricalState state = new MotorElectricalState();
    for (BrushlessMotorPreset preset : MOTORS) {
      for (double limit : new double[] {40.0, 150.0}) {
        for (Mode mode : Mode.values()) {
          for (int holdTicks : new int[] {1, 7, 250}) {
            BrushlessMotorThermalModel motor = motor(preset, limit, 100.0);
            double velocity = 0.0;
            for (int tick = 0; tick < 20_000; tick++) {
              double command = EXTREME_COMMANDS[(tick / holdTicks) % EXTREME_COMMANDS.length];
              double bus = BUS_VOLTAGES[(tick / 333) % BUS_VOLTAGES.length];
              step(motor, mode, command, bus, velocity, state);
              velocity += state.shaftTorqueNm() / ROTOR_INERTIA * STEP_SECONDS;
              String where = preset.name() + " " + mode + " limit " + limit + " hold " + holdTicks;
              assertInsideEnvelope(preset, limit, bus, state, where + " tick " + tick);
              assertTrue(Double.isFinite(velocity), where + " tick " + tick);
            }
          }
        }
      }
    }
  }

  /** A NaN or infinite command is rejected before it can reach the state of the motor. */
  @Test
  void nonFiniteCommandsAreRejectedWithoutCorruptingTheMotor() {
    for (Mode mode : Mode.values()) {
      for (double bad :
          new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
        BrushlessMotorThermalModel motor = motor(BrushlessMotorPreset.KRAKEN_X60_FOC, 80.0, 60.0);
        MotorElectricalState state = new MotorElectricalState();
        step(motor, mode, 30.0, BUS_VOLTS, 100.0, state);
        double torqueBefore = state.shaftTorqueNm();

        assertThrows(
            IllegalArgumentException.class,
            () -> step(motor, mode, bad, BUS_VOLTS, 100.0, state),
            mode + " accepted " + bad);
        assertEquals(torqueBefore, state.shaftTorqueNm(), 0.0, "output was overwritten");

        BrushlessMotorThermalModel reference =
            motor(BrushlessMotorPreset.KRAKEN_X60_FOC, 80.0, 60.0);
        MotorElectricalState expected = new MotorElectricalState();
        step(reference, mode, 30.0, BUS_VOLTS, 100.0, expected);
        step(reference, mode, 30.0, BUS_VOLTS, 100.0, expected);
        step(motor, mode, 30.0, BUS_VOLTS, 100.0, state);
        assertEquals(expected.shaftTorqueNm(), state.shaftTorqueNm(), 0.0, mode + " " + bad);
        assertEquals(
            expected.windingTemperatureCelsius(),
            state.windingTemperatureCelsius(),
            0.0,
            mode + " " + bad);
      }
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Force actuators: climber winch cable and intake roller
  // ---------------------------------------------------------------------------------------------

  @Test
  void climberCableTensionClampsBetweenSlackAndBreakingLoad() {
    double breaking = 4_000.0;
    double drumRadius = 0.02;
    UnilateralClimberCableModel cable =
        new UnilateralClimberCableModel(200_000.0, 500.0, drumRadius, breaking);

    // Rest: no stretch and no motion means no load.
    assertCable(0.0, false, drumRadius, cable.evaluate(1.0, 1.0, 0.0), "rest");
    // Linear region: 10 mm of stretch at 200 kN/m.
    assertCable(2_000.0, true, drumRadius, cable.evaluate(1.0, 1.01, 0.0), "linear");
    // Upper bound: stretch or stretch rate far beyond breaking load.
    assertCable(breaking, true, drumRadius, cable.evaluate(1.0, 1.0e6, 0.0), "huge stretch");
    assertCable(breaking, true, drumRadius, cable.evaluate(1.0, 1.01, 1.0e9), "huge rate");
    assertCable(breaking, true, drumRadius, cable.evaluate(0.0, 1.0e150, 1.0e150), "extreme");
    // Lower bound: a cable cannot push, however fast it slackens or however slack it is.
    assertCable(0.0, false, drumRadius, cable.evaluate(1.0, 1.01, -1.0e9), "fast slackening");
    assertCable(0.0, false, drumRadius, cable.evaluate(1.0e150, 0.0, 1.0e150), "very slack");
  }

  @Test
  void intakeRollerDriveForceClampsAtTheCoulombLimitInBothDirections() {
    double rollerRadius = 0.03;
    CompliantIntakeRollerModel roller =
        new CompliantIntakeRollerModel(rollerRadius, 0.10, 5_000.0, 0.8, 400.0);
    double piece = 0.12; // 20 mm interference: 100 N normal force, 80 N traction limit.
    double traction = 80.0;

    RollerContactResult rest = roller.evaluate(piece, 0.0, 0.0);
    assertEquals(0.0, rest.tangentialDriveForceNewtons(), 0.0, "rest");
    assertEquals(0.0, rest.rollerReactionTorqueNewtonMeters(), 0.0, "rest");

    RollerContactResult linear = roller.evaluate(piece, 0.0, -0.1);
    assertOnBound(40.0, linear.tangentialDriveForceNewtons(), "linear");

    for (double omega : new double[] {1.0e9, -1.0e9, 1.0e150, -1.0e150}) {
      RollerContactResult result = roller.evaluate(piece, omega, 0.0);
      double sign = Math.signum(omega);
      String where = "omega " + omega;
      assertOnBound(sign * traction, result.tangentialDriveForceNewtons(), where);
      assertOnBound(
          -sign * traction * rollerRadius, result.rollerReactionTorqueNewtonMeters(), where);
      assertTrue(Double.isFinite(result.slipSpeedMetersPerSecond()), where);
    }
  }

  // ---------------------------------------------------------------------------------------------
  // MuJoCo actuators: ctrlrange and forcerange (skipped without yaps_native)
  // ---------------------------------------------------------------------------------------------

  @Test
  void mujocoActuatorRangesClampJointForceAtTheConfiguredMinAndMax() {
    Path library = NativeLibraryTestSupport.requireMujoco();
    for (double command : MUJOCO_COMMANDS) {
      try (NativePhysicsBridge bridge = openRangedScene(library)) {
        assertEquals(
            List.of("ctrl_limited", "force_limited", "position_force_limited"),
            bridge.actuatorNames());
        for (int actuator = 0; actuator < MUJOCO_GAIN.length; actuator++) {
          bridge.queueActuatorCommand(actuator, 0, command, BUS_VOLTS);
        }
        bridge.step(STEP_SECONDS);
        for (int actuator = 0; actuator < MUJOCO_GAIN.length; actuator++) {
          double expected =
              Math.clamp(
                  MUJOCO_GAIN[actuator] * command,
                  MUJOCO_MIN_FORCE[actuator],
                  MUJOCO_MAX_FORCE[actuator]);
          double applied = bridge.jointVelocity(actuator) * SLIDER_MASS_KILOGRAMS / STEP_SECONDS;
          assertEquals(
              expected,
              applied,
              1.0e-9 * Math.max(1.0, Math.abs(expected)),
              bridge.actuatorNames().get(actuator) + " command " + command);
        }
      }
    }
  }

  @Test
  void mujocoZeroCommandHoldsRestAndExtremeStepsStayFinite() {
    try (NativePhysicsBridge bridge = openRangedScene(NativeLibraryTestSupport.requireMujoco())) {
      for (int tick = 0; tick < 2_000; tick++) {
        for (int actuator = 0; actuator < MUJOCO_GAIN.length; actuator++) {
          bridge.queueActuatorCommand(actuator, 0, 0.0, BUS_VOLTS);
        }
        bridge.step(STEP_SECONDS);
      }
      for (int joint = 0; joint < MUJOCO_GAIN.length; joint++) {
        assertEquals(0.0, bridge.jointPosition(joint), 0.0, "joint " + joint + " drifted");
        assertEquals(0.0, bridge.jointVelocity(joint), 0.0, "joint " + joint + " drifted");
      }

      int ticks = 2_000;
      for (int tick = 0; tick < ticks; tick++) {
        double command = (tick / 100) % 2 == 0 ? 1.0e9 : -1.0e9;
        for (int actuator = 0; actuator < MUJOCO_GAIN.length; actuator++) {
          bridge.queueActuatorCommand(actuator, 0, command, BUS_VOLTS);
        }
        bridge.step(STEP_SECONDS);
        for (int joint = 0; joint < MUJOCO_GAIN.length; joint++) {
          double position = bridge.jointPosition(joint);
          double velocity = bridge.jointVelocity(joint);
          String where = "joint " + joint + " tick " + tick;
          assertTrue(Double.isFinite(position) && Double.isFinite(velocity), where);
          double largestForce =
              Math.max(Math.abs(MUJOCO_MIN_FORCE[joint]), Math.abs(MUJOCO_MAX_FORCE[joint]));
          double reachable = largestForce / SLIDER_MASS_KILOGRAMS * (tick + 1) * STEP_SECONDS;
          assertTrue(Math.abs(velocity) <= reachable * (1.0 + 1.0e-9), where + " " + velocity);
        }
      }
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------------------------

  private static NativePhysicsBridge openRangedScene(final Path library) {
    NativePhysicsBridge bridge =
        NativePhysicsBridge.open(
            library,
            new PhysicsKernelConfig()
                .withSubstepSeconds(STEP_SECONDS)
                .withGravityMetersPerSecondSquared(0.0));
    bridge.loadMjcf(RANGED_SCENE);
    return bridge;
  }

  private static BrushlessMotorThermalModel motor(
      final BrushlessMotorPreset preset, final double statorLimitAmps, final double supplyAmps) {
    return new BrushlessMotorThermalModel(preset, statorLimitAmps, supplyAmps, AMBIENT_CELSIUS);
  }

  private static void step(
      final BrushlessMotorThermalModel motor,
      final Mode mode,
      final double command,
      final double busVolts,
      final double rotorRadPerSec,
      final MotorElectricalState output) {
    switch (mode) {
      case VOLTAGE -> motor.stepVoltage(command, busVolts, rotorRadPerSec, STEP_SECONDS, output);
      case TORQUE_CURRENT_FOC ->
          motor.stepTorqueCurrentFoc(command, busVolts, rotorRadPerSec, STEP_SECONDS, output);
    }
  }

  /**
   * Torque is at most {@code K_t * (limit + free current)}: the stator current is clamped to the
   * limit and the free-running drag can add to it when the rotor is back-driven.
   */
  private static void assertInsideEnvelope(
      final BrushlessMotorPreset preset,
      final double statorLimitAmps,
      final double busVolts,
      final MotorElectricalState state,
      final String where) {
    assertTrue(Double.isFinite(state.appliedVoltageVolts()), where + " voltage");
    assertTrue(Double.isFinite(state.statorCurrentAmps()), where + " stator current");
    assertTrue(Double.isFinite(state.supplyCurrentAmps()), where + " supply current");
    assertTrue(Double.isFinite(state.shaftTorqueNm()), where + " torque");
    assertTrue(Double.isFinite(state.windingTemperatureCelsius()), where + " winding");
    assertTrue(Double.isFinite(state.housingTemperatureCelsius()), where + " housing");

    assertTrue(
        Math.abs(state.statorCurrentAmps()) <= statorLimitAmps * (1.0 + ON_BOUND),
        where + " stator current " + state.statorCurrentAmps());
    double torqueBound =
        preset.torqueConstantNmPerAmp() * (statorLimitAmps + preset.freeCurrentAmps());
    assertTrue(
        Math.abs(state.shaftTorqueNm()) <= torqueBound * (1.0 + ON_BOUND),
        where + " torque " + state.shaftTorqueNm() + " above " + torqueBound);
    assertTrue(
        Math.abs(state.appliedVoltageVolts()) <= busVolts,
        where + " voltage " + state.appliedVoltageVolts() + " above bus " + busVolts);
  }

  private static void assertOnBound(
      final double expected, final double actual, final String where) {
    assertEquals(expected, actual, ON_BOUND * Math.abs(expected), where);
  }

  private static void assertCable(
      final double tension,
      final boolean taut,
      final double drumRadius,
      final CableTensionResult result,
      final String where) {
    assertTrue(Double.isFinite(result.tensionNewtons()), where);
    assertTrue(Double.isFinite(result.extensionMeters()), where);
    assertTrue(Double.isFinite(result.drumTorqueNewtonMeters()), where);
    assertEquals(tension, result.tensionNewtons(), ON_BOUND * tension, where);
    assertEquals(tension * drumRadius, result.drumTorqueNewtonMeters(), ON_BOUND * tension, where);
    assertEquals(taut, result.taut(), where);
  }
}
