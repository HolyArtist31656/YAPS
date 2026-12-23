// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Unit verification tests for 3D IMU, AprilTag vision, raycast LiDAR, VIO, and AdvantageScope. */
final class SensorRealismVerificationTest {

  @Test
  void cosineOfTurnsMatchesStrictMath() {
    int steps = 100_000;
    for (int i = 0; i <= steps; i++) {
      double turns = (double) i / steps;
      assertEquals(
          StrictMath.cos(2.0 * Math.PI * turns),
          BodyFrameImuModel.cosineOfTurns(turns),
          1.0e-15,
          () -> "turns: " + turns);
    }
  }

  @Test
  void bodyFrameImuPreservesGravityNormOnTiltedChassisAndDeterministicSeed() {
    BodyFrameImuModel imuA = new BodyFrameImuModel(BodyFrameImuPreset.PIGEON_TWO, 42L);
    BodyFrameImuModel imuB = new BodyFrameImuModel(BodyFrameImuPreset.PIGEON_TWO, 42L);

    double halfPitch = Math.toRadians(30.0) * 0.5;
    double qw = Math.cos(halfPitch);
    double qy = Math.sin(halfPitch);

    BodyFrameImuModel.ImuSample noiseless =
        imuA.sample(qw, 0.0, qy, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.004, false);
    assertEquals(
        BodyFrameImuModel.STANDARD_GRAVITY_MPS2, noiseless.specificForceMagnitudeMpsSq(), 1.0e-9);
    assertTrue(Math.abs(noiseless.accelXMpsSq()) > 4.0);

    BodyFrameImuModel.ImuSample noisyA =
        imuA.sample(qw, 0.0, qy, 0.0, 1.0, 0.0, 0.0, 0.1, 0.0, 0.5, 0.004, true);
    BodyFrameImuModel.ImuSample noisyB =
        imuB.sample(qw, 0.0, qy, 0.0, 1.0, 0.0, 0.0, 0.1, 0.0, 0.5, 0.004, true);
    assertEquals(noisyA, noisyB);
  }

  @Test
  void aprilTagCameraDetectsCenteredTargetAndRejectsExcessiveMotionBlur() {
    AprilTagCameraModel camera =
        new AprilTagCameraModel(AprilTagCameraModel.CameraCalibration.LIMELIGHT_FOUR);

    AprilTagCameraModel.TagObservation crisp = camera.projectTag(0.1, -0.05, 3.0, 0.5);
    AprilTagCameraModel.TagObservation blurred = camera.projectTag(0.1, -0.05, 3.0, 10.0);
    AprilTagCameraModel.TagObservation farTarget = camera.projectTag(0.1, -0.05, 6.0, 0.5);

    assertTrue(crisp.detected());
    assertFalse(blurred.detected());
    assertTrue(farTarget.estimatedPositionStdDevMeters() > crisp.estimatedPositionStdDevMeters());
  }

  @Test
  void raycastTimeOfFlightDetectsBoxHitAndMiss() {
    RaycastTimeOfFlightModel tof = new RaycastTimeOfFlightModel(0.05, 4.0);
    RaycastTimeOfFlightModel.AxisAlignedBox wall =
        new RaycastTimeOfFlightModel.AxisAlignedBox(2.0, -1.0, 0.0, 2.5, 1.0, 2.0);

    RaycastTimeOfFlightModel.RangeMeasurement hit =
        tof.castAgainstBox(0.0, 0.0, 0.5, 1.0, 0.0, 0.0, wall);
    RaycastTimeOfFlightModel.RangeMeasurement miss =
        tof.castAgainstBox(0.0, 0.0, 0.5, 0.0, 1.0, 0.0, wall);

    assertTrue(hit.targetDetected());
    assertEquals(2.0, hit.distanceMeters(), 1.0e-9);
    assertTrue(hit.signalStrength() > 0.0);
    assertFalse(miss.targetDetected());
    assertEquals(4.0, miss.distanceMeters(), 1.0e-9);
  }

  @Test
  void vioDriftAccumulatesAndShockTriggersDropoutUntilRelocalized() {
    VisualInertialOdometryModel vio = new VisualInertialOdometryModel(0.005, 0.002, 35.0);

    VisualInertialOdometryModel.VioEstimate steady = vio.update(2.0, 1.0, 0.5, 2.0, 4.0);
    assertTrue(steady.trackingHealthy());
    assertEquals(2.01, steady.estimatedXMeters(), 1.0e-9);

    VisualInertialOdometryModel.VioEstimate shocked = vio.update(2.1, 1.0, 0.5, 0.1, 45.0);
    assertFalse(shocked.trackingHealthy());

    vio.relocalize();
    VisualInertialOdometryModel.VioEstimate recovered = vio.update(2.1, 1.0, 0.5, 0.0, 0.0);
    assertTrue(recovered.trackingHealthy());
    assertEquals(2.1, recovered.estimatedXMeters(), 1.0e-9);
  }

  @Test
  void advantageScopeBridgeTransformsCenterAndRedAllianceFramesSymmetrically() {
    AdvantageScopePoseBridge bridge = new AdvantageScopePoseBridge(16.54, 8.21);
    AdvantageScopePoseBridge.TelemetryPose blue =
        new AdvantageScopePoseBridge.TelemetryPose(4.0, 2.0, 0.5, 1.0, 0.0, 0.0, 0.0);

    AdvantageScopePoseBridge.TelemetryPose center = bridge.toCenterOrigin(blue);
    assertEquals(4.0 - 8.27, center.xMeters(), 1.0e-9);
    assertEquals(2.0 - 4.105, center.yMeters(), 1.0e-9);
    assertEquals(7, center.toDoubleArray().length);

    AdvantageScopePoseBridge.TelemetryPose red = bridge.toRedAllianceFrame(blue);
    AdvantageScopePoseBridge.TelemetryPose roundTrip = bridge.toRedAllianceFrame(red);
    assertEquals(blue.xMeters(), roundTrip.xMeters(), 1.0e-9);
    assertEquals(blue.yMeters(), roundTrip.yMeters(), 1.0e-9);
    assertEquals(1.0, Math.abs(roundTrip.qw()), 1.0e-9);
  }
}
