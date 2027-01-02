// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.electrical;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

/**
 * Dyno-style characterization of the Kraken X60 presets and of the electrical bus equations.
 *
 * <p>The nominal dyno figures below differ slightly from the WPILib constants that the presets use
 * (up to 2.3% in stall current), so the comparison against them has a 2.5% band. The model's own
 * equations are checked exactly.
 */
final class KrakenX60DynoCharacterizationTest {

  private static final double BUS_VOLTS = 12.0;
  private static final double DT_SECONDS = 0.001;
  private static final double AMBIENT_CELSIUS = 25.0;
  private static final double NO_LIMIT_AMPS = 1.0e6;
  private static final double STATOR_LIMIT_AMPS = 60.0;
  private static final double SUPPLY_LIMIT_AMPS = 40.0;
  private static final double ESC_EFFICIENCY = 0.95;
  private static final double QUIESCENT_AMPS = 0.05;
  private static final double ELECTRONICS_AMPS = 6.0;
  private static final double DATASHEET_TOLERANCE = 0.025;
  private static final double EXACT = 1.0e-9;
  private static final double[] SPEED_FRACTIONS = {0.0, 0.25, 0.5, 0.75, 1.0};

  /** Nominal dyno figures of one commutation mode. */
  private record Dyno(
      BrushlessMotorPreset preset,
      double freeSpeedRpm,
      double stallTorqueNm,
      double stallCurrentAmps) {}

  private static final List<Dyno> DYNOS =
      List.of(
          new Dyno(BrushlessMotorPreset.KRAKEN_X60_TRAPEZOIDAL, 6000.0, 7.09, 366.0),
          new Dyno(BrushlessMotorPreset.KRAKEN_X60_FOC, 5800.0, 9.37, 483.0));

  private static BrushlessMotorThermalModel motor(
      final BrushlessMotorPreset preset, final double statorLimit, final double supplyLimit) {
    return new BrushlessMotorThermalModel(preset, statorLimit, supplyLimit, AMBIENT_CELSIUS);
  }

  /** Full-output operating point of a cold, unlimited motor. */
  private static MotorElectricalState fullOutput(
      final BrushlessMotorPreset preset, final double radPerSec) {
    MotorElectricalState state = new MotorElectricalState();
    motor(preset, NO_LIMIT_AMPS, NO_LIMIT_AMPS)
        .stepVoltage(BUS_VOLTS, BUS_VOLTS, radPerSec, DT_SECONDS, state);
    return state;
  }

  @Test
  void envelopeMatchesNominalDynoFiguresAtFiveSpeedPoints() {
    for (Dyno dyno : DYNOS) {
      for (double fraction : SPEED_FRACTIONS) {
        double radPerSec = fraction * dyno.freeSpeedRpm() * 2.0 * Math.PI / 60.0;
        MotorElectricalState state = fullOutput(dyno.preset(), radPerSec);
        String label = dyno.preset().name() + " at " + fraction;
        // The dyno figures list no free current, so the preset's is used for the no-load end.
        double freeAmps = dyno.preset().freeCurrentAmps();
        double expectedAmps =
            dyno.stallCurrentAmps() - (dyno.stallCurrentAmps() - freeAmps) * fraction;

        assertEquals(
            dyno.stallTorqueNm() * (1.0 - fraction),
            state.shaftTorqueNm(),
            DATASHEET_TOLERANCE * dyno.stallTorqueNm(),
            label + " torque");
        assertEquals(
            expectedAmps,
            state.statorCurrentAmps(),
            DATASHEET_TOLERANCE * dyno.stallCurrentAmps(),
            label + " current");
      }
    }
  }

  @Test
  void envelopeFollowsTheLinearMotorEquationExactly() {
    for (Dyno dyno : DYNOS) {
      BrushlessMotorPreset preset = dyno.preset();
      double stall = preset.stallCurrentAmps();
      double free = preset.freeCurrentAmps();
      for (double fraction : SPEED_FRACTIONS) {
        MotorElectricalState state = fullOutput(preset, fraction * preset.freeSpeedRadPerSec());
        double amps = stall - (stall - free) * fraction;
        // Drag only acts on a turning rotor, so the stall point carries the whole stall torque.
        double torque = preset.torqueConstantNmPerAmp() * (fraction == 0.0 ? amps : amps - free);

        assertEquals(amps, state.statorCurrentAmps(), EXACT, preset.name());
        assertEquals(torque, state.shaftTorqueNm(), EXACT, preset.name());
      }
    }
  }

  @Test
  void focTorqueCurrentModeReachesTheSameEnvelope() {
    BrushlessMotorPreset preset = BrushlessMotorPreset.KRAKEN_X60_FOC;
    for (double fraction : SPEED_FRACTIONS) {
      double radPerSec = fraction * preset.freeSpeedRadPerSec();
      MotorElectricalState voltage = fullOutput(preset, radPerSec);
      MotorElectricalState current = new MotorElectricalState();
      motor(preset, NO_LIMIT_AMPS, NO_LIMIT_AMPS)
          .stepTorqueCurrentFoc(NO_LIMIT_AMPS, BUS_VOLTS, radPerSec, DT_SECONDS, current);

      assertEquals(voltage.statorCurrentAmps(), current.statorCurrentAmps(), EXACT);
      assertEquals(voltage.shaftTorqueNm(), current.shaftTorqueNm(), EXACT);
    }
  }

  @Test
  void supplyCurrentIsStatorTimesDutyPlusLossAndRespectsLimits() {
    boolean sawRegeneration = false;
    boolean sawSupplyLimit = false;
    MotorElectricalState state = new MotorElectricalState();
    for (Dyno dyno : DYNOS) {
      for (double bus : new double[] {7.0, 10.0, 12.6}) {
        for (double fraction : new double[] {-1.5, -0.5, 0.0, 0.5, 1.0, 1.5}) {
          for (double command : new double[] {-14.0, -12.0, -6.0, 0.0, 6.0, 12.0, 14.0}) {
            double radPerSec = fraction * dyno.preset().freeSpeedRadPerSec();
            BrushlessMotorThermalModel model = motor(dyno.preset(), 80.0, SUPPLY_LIMIT_AMPS);
            double preview = model.previewSupplyCurrentVoltage(command, bus, radPerSec);
            model.stepVoltage(command, bus, radPerSec, DT_SECONDS, state);

            double duty = state.appliedVoltageVolts() / bus;
            double ideal = duty * state.statorCurrentAmps();
            double loss = Math.abs(ideal) * (1.0 / ESC_EFFICIENCY - 1.0) + QUIESCENT_AMPS;
            double supply = state.supplyCurrentAmps();

            assertTrue(Math.abs(duty) <= 1.0 + EXACT, "duty " + duty);
            assertTrue(Math.abs(state.statorCurrentAmps()) <= 80.0 + EXACT);
            assertTrue(supply <= ideal + loss + EXACT, "supply " + supply);
            assertTrue(supply >= ideal - EXACT, "a converter cannot create energy");
            assertTrue(supply <= SUPPLY_LIMIT_AMPS + EXACT, "limit " + supply);
            assertEquals(preview, supply, EXACT);
            sawRegeneration |= supply < 0.0;
            sawSupplyLimit |= Math.abs(supply - SUPPLY_LIMIT_AMPS) < EXACT;
          }
        }
      }
    }
    assertTrue(sawRegeneration);
    assertTrue(sawSupplyLimit);
  }

  @Test
  void regenerativeBrakingNeverAppliesMoreThanTheBusVoltage() {
    MotorElectricalState state = new MotorElectricalState();
    for (Dyno dyno : DYNOS) {
      BrushlessMotorPreset preset = dyno.preset();

      // Brake command below the speed limit: energy returns to the bus.
      motor(preset, STATOR_LIMIT_AMPS, SUPPLY_LIMIT_AMPS)
          .stepVoltage(0.0, BUS_VOLTS, 0.8 * preset.freeSpeedRadPerSec(), DT_SECONDS, state);
      assertEquals(-STATOR_LIMIT_AMPS, state.statorCurrentAmps(), EXACT);
      assertTrue(state.appliedVoltageVolts() > 0.0);
      assertTrue(state.appliedVoltageVolts() < BUS_VOLTS);
      assertTrue(state.supplyCurrentAmps() < 0.0);

      // Overspeed in both directions: back-EMF exceeds the bus and the output clamps to it.
      for (double direction : new double[] {1.0, -1.0}) {
        motor(preset, STATOR_LIMIT_AMPS, SUPPLY_LIMIT_AMPS)
            .stepVoltage(
                direction * 30.0,
                BUS_VOLTS,
                direction * 1.5 * preset.freeSpeedRadPerSec(),
                DT_SECONDS,
                state);
        assertEquals(direction * BUS_VOLTS, state.appliedVoltageVolts(), EXACT);
        assertEquals(-direction * STATOR_LIMIT_AMPS, state.statorCurrentAmps(), EXACT);
        assertTrue(state.supplyCurrentAmps() < 0.0);
      }
    }
  }

  /** Several X60 motors, alternating trapezoidal and FOC, on one battery. */
  private static final class Bus {
    private final LeadAcidBatteryModel battery = LeadAcidBatteryModel.freshCompetitionPack();
    private final List<BrushlessMotorThermalModel> motors = new ArrayList<>();
    private final MotorElectricalState state = new MotorElectricalState();

    private Bus(final int motorCount) {
      for (int i = 0; i < motorCount; i++) {
        motors.add(motor(DYNOS.get(i % 2).preset(), STATOR_LIMIT_AMPS, SUPPLY_LIMIT_AMPS));
      }
    }

    private double loadAmps(final double bus, final double speedFraction, final double output) {
      double total = ELECTRONICS_AMPS;
      for (int i = 0; i < motors.size(); i++) {
        double radPerSec = speedFraction * DYNOS.get(i % 2).preset().freeSpeedRadPerSec();
        total +=
            i % 2 == 0
                ? motors.get(i).previewSupplyCurrentVoltage(12.0 * output, bus, radPerSec)
                : motors
                    .get(i)
                    .previewSupplyCurrentTorqueCurrentFoc(
                        STATOR_LIMIT_AMPS * output, bus, radPerSec);
      }
      return total;
    }

    private double residual(final double bus, final double speedFraction, final double output) {
      return bus
          - battery.previewTerminalVoltageVolts(loadAmps(bus, speedFraction, output), DT_SECONDS);
    }

    /** Highest bus voltage at which the battery and all motors agree. */
    private double solve(final double speedFraction, final double output) {
      double high = 32.0;
      assertTrue(residual(high, speedFraction, output) > 0.0);
      double low = high - 0.25;
      while (low > 0.0 && residual(low, speedFraction, output) > 0.0) {
        high = low;
        low -= 0.25;
      }
      for (int i = 0; i < 60; i++) {
        double mid = 0.5 * (low + high);
        if (residual(mid, speedFraction, output) <= 0.0) {
          low = mid;
        } else {
          high = mid;
        }
      }
      return 0.5 * (low + high);
    }

    /** Steps all motors and the battery by 1 ms and returns the summed bus current. */
    private double step(final double speedFraction, final double output) {
      double bus = solve(speedFraction, output);
      double predictedAmps = loadAmps(bus, speedFraction, output);
      double total = ELECTRONICS_AMPS;
      for (int i = 0; i < motors.size(); i++) {
        double radPerSec = speedFraction * DYNOS.get(i % 2).preset().freeSpeedRadPerSec();
        if (i % 2 == 0) {
          motors.get(i).stepVoltage(12.0 * output, bus, radPerSec, DT_SECONDS, state);
        } else {
          motors
              .get(i)
              .stepTorqueCurrentFoc(STATOR_LIMIT_AMPS * output, bus, radPerSec, DT_SECONDS, state);
        }
        assertTrue(Math.abs(state.appliedVoltageVolts()) <= bus + EXACT);
        assertTrue(state.supplyCurrentAmps() <= SUPPLY_LIMIT_AMPS + EXACT);
        total += state.supplyCurrentAmps();
      }
      assertEquals(predictedAmps, total, EXACT, "Kirchhoff current sum");
      assertEquals(bus, battery.step(total, DT_SECONDS), EXACT, "Kirchhoff bus voltage");
      return total;
    }
  }

  @Test
  void multiMotorBusStaysKirchhoffConsistentAtOneKilohertz() {
    Bus bus = new Bus(8);
    double openCircuit = bus.battery.openCircuitVoltageVolts();

    for (int i = 0; i < 300; i++) {
      assertTrue(bus.step(0.0, 1.0) > ELECTRONICS_AMPS, "stall draws power");
    }
    assertTrue(bus.battery.terminalVoltageVolts() < openCircuit - 1.0);
    for (int i = 0; i < 300; i++) {
      bus.step(0.5, 1.0);
    }
    assertTrue(bus.battery.terminalVoltageVolts() < openCircuit - 1.0);
    for (int i = 0; i < 300; i++) {
      bus.step(0.5, -1.0);
    }
    for (int i = 0; i < 300; i++) {
      bus.step(0.8, 0.0);
    }
    // The FOC motors hold zero current at zero output, so braking needs a negative command.
    for (int i = 0; i < 300; i++) {
      assertTrue(bus.step(0.8, -0.1) < 0.0, "braking charges the bus");
    }
    assertTrue(bus.battery.terminalVoltageVolts() > bus.battery.openCircuitVoltageVolts());
  }

  @Test
  void moreMotorsSagTheBusFurther() {
    double previous = Double.POSITIVE_INFINITY;
    for (int motorCount : new int[] {1, 2, 4, 8}) {
      Bus bus = new Bus(motorCount);
      bus.step(0.5, 1.0);
      double terminal = bus.battery.terminalVoltageVolts();
      assertTrue(terminal < previous, motorCount + " motors: " + terminal);
      previous = terminal;
    }
  }

  @Test
  void javaSourcesArePureSevenBitAscii() throws IOException {
    // Gradle runs tests in the module folder, one level below the repository root.
    Path root = Path.of("..");
    assertTrue(Files.isRegularFile(root.resolve("settings.gradle.kts")), "repository root");

    // Only source folders, so that build output changing during the walk cannot break the test.
    for (String folder :
        new String[] {"yaps-spi/src", "yaps-core/src", "yaps-adapters/src", "examples"}) {
      List<Path> sources;
      try (Stream<Path> files = Files.walk(root.resolve(folder))) {
        sources =
            files
                .filter(path -> path.toString().endsWith(".java"))
                .filter(Files::isRegularFile)
                .toList();
      }
      assertFalse(sources.isEmpty(), folder);
      for (Path source : sources) {
        for (byte value : Files.readAllBytes(source)) {
          assertTrue(value > 0, () -> "Non-ASCII byte in " + source);
        }
      }
    }
  }
}
