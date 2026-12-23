// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.adapters.wpilib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import yaps.core.config.RobotSimulationConfig;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.runtime.YapsWorld;
import yaps.core.runtime.YapsWorldSnapshot;

/** Verifies that the swerve bridge feeds simulated encoders and steers with module angles. */
@SuppressWarnings("deprecation") // Covers the API that SimWorld replaces.
final class SwerveSimBridgeEncoderFeedbackTest {

  private static final int MODULES = 4;

  /** One simulated drive motor: a commanded voltage and the latest state sent back to it. */
  private static final class DriveMotor {
    private final double volts;
    private final WpilibMotorControllerAdapter adapter;
    private int publishCount;
    private double rotorPosition;
    private double rotorVelocity;
    private double supplyVoltage;
    private double statorCurrent;
    private double time;

    private DriveMotor(final double volts) {
      this.volts = volts;
      this.adapter =
          new WpilibMotorControllerAdapter(
              "drive",
              () -> this.volts,
              (position, velocity, busVolts, amps, seconds) -> {
                publishCount++;
                rotorPosition = position;
                rotorVelocity = velocity;
                supplyVoltage = busVolts;
                statorCurrent = amps;
                time = seconds;
              });
    }
  }

  private static DriveMotor[] motors(final double leftVolts, final double rightVolts) {
    return new DriveMotor[] {
      new DriveMotor(leftVolts),
      new DriveMotor(rightVolts),
      new DriveMotor(leftVolts),
      new DriveMotor(rightVolts)
    };
  }

  private static RobotSimulationConfig.Builder robot() {
    return RobotSimulationConfig.builder()
        .withYassSwerve(SwerveWheelPreset.BILLET_BLUE_NITRILE, 55.0, 0.58)
        .withDeterministicSeed(1337L);
  }

  private static RobotSimulationConfig registered(final DriveMotor... motors) {
    RobotSimulationConfig.Builder builder = robot();
    for (DriveMotor motor : motors) {
      builder.withHardwareAdapter(motor.adapter);
    }
    return builder.build();
  }

  private static WpilibSwerveSimBridge bridge(
      final RobotSimulationConfig config, final DriveMotor... motors) {
    return new WpilibSwerveSimBridge(
        YapsWorld.createHeadless(config),
        motors[0].adapter,
        motors[1].adapter,
        motors[2].adapter,
        motors[3].adapter,
        volts -> {},
        pose -> {});
  }

  @Test
  void unregisteredAdaptersReceiveTheStateOfTheirOwnModule() {
    DriveMotor[] motors = motors(3.0, 6.0);
    try (WpilibSwerveSimBridge bridge = bridge(robot().build(), motors)) {
      double previousPosition = 0.0;
      for (int tick = 1; tick <= 10; tick++) {
        YapsWorldSnapshot snapshot = bridge.update();
        for (DriveMotor motor : motors) {
          assertEquals(tick, motor.publishCount);
          assertEquals(0.02 * tick, motor.time, 1.0e-9);
          assertEquals(snapshot.batteryVoltageVolts(), motor.supplyVoltage);
          assertTrue(motor.supplyVoltage > 6.0 && motor.supplyVoltage < 13.5);
        }
        assertTrue(motors[0].rotorPosition > previousPosition);
        previousPosition = motors[0].rotorPosition;
      }
      for (DriveMotor motor : motors) {
        assertTrue(motor.rotorVelocity > 10.0, "velocity=" + motor.rotorVelocity);
        assertTrue(motor.statorCurrent != 0.0);
      }
      assertTrue(motors[1].rotorPosition > motors[0].rotorPosition + 1.0);
      assertTrue(motors[3].rotorPosition > motors[2].rotorPosition + 1.0);
    }
  }

  @Test
  void registeringTheSameAdaptersDoesNotCountRotationTwice() {
    DriveMotor[] bridged = motors(3.0, 6.0);
    DriveMotor[] both = motors(3.0, 6.0);
    try (WpilibSwerveSimBridge first = bridge(robot().build(), bridged);
        WpilibSwerveSimBridge second = bridge(registered(both), both)) {
      for (int tick = 1; tick <= 25; tick++) {
        assertEquals(first.update().robotPoseBlueOrigin(), second.update().robotPoseBlueOrigin());
        for (int module = 0; module < MODULES; module++) {
          assertEquals(bridged[module].rotorPosition, both[module].rotorPosition);
          assertEquals(bridged[module].rotorVelocity, both[module].rotorVelocity);
          assertEquals(bridged[module].statorCurrent, both[module].statorCurrent);
          assertEquals(bridged[module].supplyVoltage, both[module].supplyVoltage);
          assertEquals(bridged[module].time, both[module].time);
          // YapsWorld publishes at 250 Hz. A second update by the bridge would make it 6 per tick.
          assertEquals(5 * tick, both[module].publishCount);
        }
      }
      assertTrue(both[0].rotorPosition > 1.0);
    }
  }

  @Test
  void adapterRegisteredForAnotherModuleIsRejected() {
    DriveMotor[] motors = motors(6.0, 6.0);
    try (YapsWorld world =
        YapsWorld.createHeadless(registered(motors[1], motors[0], motors[2], motors[3]))) {
      IllegalArgumentException error =
          assertThrows(
              IllegalArgumentException.class,
              () ->
                  new WpilibSwerveSimBridge(
                      world,
                      motors[0].adapter,
                      motors[1].adapter,
                      motors[2].adapter,
                      motors[3].adapter,
                      volts -> {},
                      pose -> {}));
      assertTrue(String.valueOf(error.getMessage()).startsWith("frontLeft is registered"));
    }
  }

  @Test
  void moduleAnglesOfNinetyDegreesDriveTheRobotLeft() {
    Rotation2d left = Rotation2d.fromDegrees(90.0);
    DriveMotor[] motors = motors(6.0, 6.0);
    try (WpilibSwerveSimBridge bridge = bridge(robot().build(), motors)) {
      bridge.setModuleAngles(left, left, left, left);
      YapsWorldSnapshot start = bridge.update();
      YapsWorldSnapshot end = start;
      for (int tick = 0; tick < 40; tick++) {
        end = bridge.update();
      }
      double travel = end.robotPoseBlueOrigin().yMeters() - start.robotPoseBlueOrigin().yMeters();
      assertTrue(travel > 0.8, "travel=" + travel);
      assertEquals(
          start.robotPoseBlueOrigin().xMeters(), end.robotPoseBlueOrigin().xMeters(), 1.0e-6);
      for (DriveMotor motor : motors) {
        assertTrue(motor.rotorPosition > 100.0, "position=" + motor.rotorPosition);
      }
    }
  }

  @Test
  void angleSuppliersAreReadOnEveryUpdate() {
    Rotation2d[] angle = {Rotation2d.ZERO};
    DriveMotor[] motors = motors(6.0, 6.0);
    // Registered adapters set the voltage inside YapsWorld, and must steer all the same.
    try (WpilibSwerveSimBridge bridge =
        bridge(registered(motors), motors)
            .withModuleAngles(() -> angle[0], () -> angle[0], () -> angle[0], () -> angle[0])) {
      YapsWorldSnapshot start = bridge.update();
      for (int tick = 0; tick < 25; tick++) {
        bridge.update();
      }
      angle[0] = Rotation2d.fromDegrees(-90.0);
      YapsWorldSnapshot turned = bridge.update();
      assertTrue(
          turned.robotPoseBlueOrigin().xMeters() > start.robotPoseBlueOrigin().xMeters() + 0.4);
      assertEquals(
          start.robotPoseBlueOrigin().yMeters(), turned.robotPoseBlueOrigin().yMeters(), 0.01);
      YapsWorldSnapshot end = turned;
      for (int tick = 0; tick < 50; tick++) {
        end = bridge.update();
      }
      assertTrue(
          end.robotPoseBlueOrigin().yMeters() < turned.robotPoseBlueOrigin().yMeters() - 0.8);
    }
  }
}
