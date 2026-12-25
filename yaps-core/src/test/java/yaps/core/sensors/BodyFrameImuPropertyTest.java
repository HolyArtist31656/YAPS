// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

import java.util.SplittableRandom;
import org.junit.jupiter.api.Test;
import yaps.core.sensors.BodyFrameImuModel.ImuSample;

/** Checks the signs of all six IMU axes at random attitudes, against roll, pitch and yaw. */
final class BodyFrameImuPropertyTest {

  private static final long SEED = 0x494D55_2027L;
  private static final int TRIALS = 500;
  private static final double GRAVITY = 9.80665;

  private static double[][] matrix(final double roll, final double pitch, final double yaw) {
    double cr = Math.cos(roll);
    double sr = Math.sin(roll);
    double cp = Math.cos(pitch);
    double sp = Math.sin(pitch);
    double cy = Math.cos(yaw);
    double sy = Math.sin(yaw);
    return new double[][] {
      {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
      {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
      {-sp, cp * sr, cp * cr}
    };
  }

  private static double[] quaternion(final double roll, final double pitch, final double yaw) {
    double cr = Math.cos(0.5 * roll);
    double sr = Math.sin(0.5 * roll);
    double cp = Math.cos(0.5 * pitch);
    double sp = Math.sin(0.5 * pitch);
    double cy = Math.cos(0.5 * yaw);
    double sy = Math.sin(0.5 * yaw);
    return new double[] {
      cy * cp * cr + sy * sp * sr,
      cy * cp * sr - sy * sp * cr,
      cy * sp * cr + sy * cp * sr,
      sy * cp * cr - cy * sp * sr
    };
  }

  /** Multiplies by the transpose, which turns a world vector into a body vector. */
  private static double[] toBody(final double[][] rotation, final double[] world) {
    double[] body = new double[3];
    for (int axis = 0; axis < 3; axis++) {
      for (int row = 0; row < 3; row++) {
        body[axis] += rotation[row][axis] * world[row];
      }
    }
    return body;
  }

  @Test
  void accelerometerAndGyroFollowTheAttitudeOnEveryAxis() {
    SplittableRandom random = new SplittableRandom(SEED);
    BodyFrameImuModel imu = new BodyFrameImuModel(BodyFrameImuPreset.PIGEON_TWO, 1L);
    for (int i = 0; i < TRIALS; i++) {
      double roll = random.nextDouble(-Math.PI, Math.PI);
      double pitch = random.nextDouble(-1.5, 1.5);
      double yaw = random.nextDouble(-Math.PI, Math.PI);
      double[] accel = randomVector(random, 20.0);
      double[] omega = randomVector(random, 12.0);
      String label = "trial " + i + ": roll " + roll + ", pitch " + pitch + ", yaw " + yaw;

      double[][] rotation = matrix(roll, pitch, yaw);
      double[] q = quaternion(roll, pitch, yaw);
      // At rest an accelerometer reads +g on the axis that points up.
      double[] expectedForce =
          toBody(rotation, new double[] {accel[0], accel[1], accel[2] + GRAVITY});

      ImuSample bodyRates =
          imu.sample(
              q[0], q[1], q[2], q[3], accel[0], accel[1], accel[2], omega[0], omega[1], omega[2],
              0.004, false);
      assertArrayEquals(expectedForce, force(bodyRates), 1.0e-9, label);
      assertArrayEquals(omega, rates(bodyRates), 1.0e-9, label);

      ImuSample worldRates =
          imu.sampleWorldMotion(
              q[0], q[1], q[2], q[3], accel[0], accel[1], accel[2], omega[0], omega[1], omega[2],
              0.004, false);
      assertArrayEquals(expectedForce, force(worldRates), 1.0e-9, label);
      assertArrayEquals(toBody(rotation, omega), rates(worldRates), 1.0e-9, label);
    }
  }

  private static double[] randomVector(final SplittableRandom random, final double limit) {
    return new double[] {
      random.nextDouble(-limit, limit),
      random.nextDouble(-limit, limit),
      random.nextDouble(-limit, limit)
    };
  }

  private static double[] force(final ImuSample sample) {
    return new double[] {sample.accelXMpsSq(), sample.accelYMpsSq(), sample.accelZMpsSq()};
  }

  private static double[] rates(final ImuSample sample) {
    return new double[] {sample.gyroXRadPerSec(), sample.gyroYRadPerSec(), sample.gyroZRadPerSec()};
  }
}
