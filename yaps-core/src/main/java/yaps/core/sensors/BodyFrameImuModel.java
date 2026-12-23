// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.sensors;

import java.util.Objects;
import java.util.SplittableRandom;

/** True 3D body-frame IMU simulator with quaternion gravity projection and deterministic noise. */
public final class BodyFrameImuModel {

  /** Standard Earth gravitational acceleration magnitude in m/s^2. */
  public static final double STANDARD_GRAVITY_MPS2 = 9.80665;

  private final BodyFrameImuPreset preset;
  private final SplittableRandom random;
  private double gyroBiasXRadPerSec;
  private double gyroBiasYRadPerSec;
  private double gyroBiasZRadPerSec;

  /**
   * Body-frame specific force and angular velocity reading from a 6-axis IMU.
   *
   * @param accelXMpsSq measured body-frame X specific force in m/s^2
   * @param accelYMpsSq measured body-frame Y specific force in m/s^2
   * @param accelZMpsSq measured body-frame Z specific force in m/s^2
   * @param gyroXRadPerSec measured body-frame X angular velocity in rad/s
   * @param gyroYRadPerSec measured body-frame Y angular velocity in rad/s
   * @param gyroZRadPerSec measured body-frame Z angular velocity in rad/s
   */
  public record ImuSample(
      double accelXMpsSq,
      double accelYMpsSq,
      double accelZMpsSq,
      double gyroXRadPerSec,
      double gyroYRadPerSec,
      double gyroZRadPerSec) {

    /**
     * Returns the Euclidean norm of the measured specific-force vector in m/s^2.
     *
     * @return accelerometer vector magnitude
     */
    public double specificForceMagnitudeMpsSq() {
      return Math.sqrt(
          accelXMpsSq * accelXMpsSq + accelYMpsSq * accelYMpsSq + accelZMpsSq * accelZMpsSq);
    }
  }

  /**
   * Creates a deterministic 3D body-frame IMU simulator.
   *
   * @param preset hardware noise and sample-rate preset
   * @param deterministicSeed fixed PRNG seed for bit-exact replay
   */
  public BodyFrameImuModel(final BodyFrameImuPreset preset, final long deterministicSeed) {
    this.preset = Objects.requireNonNull(preset, "preset must not be null");
    this.random = new SplittableRandom(deterministicSeed);
  }

  /**
   * Samples body-frame specific force and angular velocity given world kinematics and attitude.
   *
   * @param qw body-to-world unit quaternion W component
   * @param qx body-to-world unit quaternion X component
   * @param qy body-to-world unit quaternion Y component
   * @param qz body-to-world unit quaternion Z component
   * @param worldAccelXMpsSq true world-frame linear acceleration X in m/s^2
   * @param worldAccelYMpsSq true world-frame linear acceleration Y in m/s^2
   * @param worldAccelZMpsSq true world-frame linear acceleration Z in m/s^2
   * @param bodyOmegaXRadPerSec true body-frame angular velocity X in rad/s
   * @param bodyOmegaYRadPerSec true body-frame angular velocity Y in rad/s
   * @param bodyOmegaZRadPerSec true body-frame angular velocity Z in rad/s
   * @param dtSeconds sample step duration in seconds
   * @param includeNoise whether to inject deterministic white noise and bias random walk
   * @return simulated body-frame IMU reading
   */
  public ImuSample sample(
      final double qw,
      final double qx,
      final double qy,
      final double qz,
      final double worldAccelXMpsSq,
      final double worldAccelYMpsSq,
      final double worldAccelZMpsSq,
      final double bodyOmegaXRadPerSec,
      final double bodyOmegaYRadPerSec,
      final double bodyOmegaZRadPerSec,
      final double dtSeconds,
      final boolean includeNoise) {
    if (!Double.isFinite(dtSeconds) || dtSeconds <= 0.0) {
      throw new IllegalArgumentException("dtSeconds must be finite and > 0");
    }
    double norm = Math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (!Double.isFinite(norm) || norm <= 1.0e-12) {
      throw new IllegalArgumentException("Quaternion must be finite and non-zero");
    }
    double nw = qw / norm;
    double nx = qx / norm;
    double ny = qy / norm;
    double nz = qz / norm;

    // Specific force in world frame: f_world = a_world - g_world, where g_world = (0, 0, -g).
    double fxWorld = worldAccelXMpsSq;
    double fyWorld = worldAccelYMpsSq;
    double fzWorld = worldAccelZMpsSq + STANDARD_GRAVITY_MPS2;

    // Rotate world vector into body frame via conjugate quaternion q* = (nw, -nx, -ny, -nz).
    double bx = rotateByConjugateX(nw, nx, ny, nz, fxWorld, fyWorld, fzWorld);
    double by = rotateByConjugateY(nw, nx, ny, nz, fxWorld, fyWorld, fzWorld);
    double bz = rotateByConjugateZ(nw, nx, ny, nz, fxWorld, fyWorld, fzWorld);

    if (!includeNoise) {
      return new ImuSample(
          bx, by, bz, bodyOmegaXRadPerSec, bodyOmegaYRadPerSec, bodyOmegaZRadPerSec);
    }

    double sqrtRate = Math.sqrt(1.0 / dtSeconds);
    double accelSigma = preset.accelNoiseDensityMpsSqSqrtHz() * sqrtRate;
    double gyroSigma = preset.gyroNoiseDensityRadPerSecSqrtHz() * sqrtRate;
    double biasStep = preset.gyroBiasInstabilityRadPerSec() * Math.sqrt(dtSeconds);

    gyroBiasXRadPerSec += nextGaussian() * biasStep;
    gyroBiasYRadPerSec += nextGaussian() * biasStep;
    gyroBiasZRadPerSec += nextGaussian() * biasStep;

    return new ImuSample(
        bx + nextGaussian() * accelSigma,
        by + nextGaussian() * accelSigma,
        bz + nextGaussian() * accelSigma,
        bodyOmegaXRadPerSec + gyroBiasXRadPerSec + nextGaussian() * gyroSigma,
        bodyOmegaYRadPerSec + gyroBiasYRadPerSec + nextGaussian() * gyroSigma,
        bodyOmegaZRadPerSec + gyroBiasZRadPerSec + nextGaussian() * gyroSigma);
  }

  /**
   * Samples the IMU from world-frame motion, as reported by a rigid-body kernel.
   *
   * <p>Both the acceleration and the angular velocity are rotated into the body frame here, so
   * callers must not rotate them first.
   *
   * @param qw body-to-world unit quaternion W component
   * @param qx body-to-world unit quaternion X component
   * @param qy body-to-world unit quaternion Y component
   * @param qz body-to-world unit quaternion Z component
   * @param worldAccelXMpsSq true world-frame linear acceleration X in m/s^2
   * @param worldAccelYMpsSq true world-frame linear acceleration Y in m/s^2
   * @param worldAccelZMpsSq true world-frame linear acceleration Z in m/s^2
   * @param worldOmegaXRadPerSec true world-frame angular velocity X in rad/s
   * @param worldOmegaYRadPerSec true world-frame angular velocity Y in rad/s
   * @param worldOmegaZRadPerSec true world-frame angular velocity Z in rad/s
   * @param dtSeconds sample step duration in seconds
   * @param includeNoise whether to inject deterministic white noise and bias random walk
   * @return simulated body-frame IMU reading
   */
  public ImuSample sampleWorldMotion(
      final double qw,
      final double qx,
      final double qy,
      final double qz,
      final double worldAccelXMpsSq,
      final double worldAccelYMpsSq,
      final double worldAccelZMpsSq,
      final double worldOmegaXRadPerSec,
      final double worldOmegaYRadPerSec,
      final double worldOmegaZRadPerSec,
      final double dtSeconds,
      final boolean includeNoise) {
    double norm = Math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (!Double.isFinite(norm) || norm <= 1.0e-12) {
      throw new IllegalArgumentException("Quaternion must be finite and non-zero");
    }
    double nw = qw / norm;
    double nx = qx / norm;
    double ny = qy / norm;
    double nz = qz / norm;
    double wx = worldOmegaXRadPerSec;
    double wy = worldOmegaYRadPerSec;
    double wz = worldOmegaZRadPerSec;
    return sample(
        nw,
        nx,
        ny,
        nz,
        worldAccelXMpsSq,
        worldAccelYMpsSq,
        worldAccelZMpsSq,
        rotateByConjugateX(nw, nx, ny, nz, wx, wy, wz),
        rotateByConjugateY(nw, nx, ny, nz, wx, wy, wz),
        rotateByConjugateZ(nw, nx, ny, nz, wx, wy, wz),
        dtSeconds,
        includeNoise);
  }

  /** Avoids Math.log and Math.cos, because their last digit may differ between CPUs. */
  private double nextGaussian() {
    double u1 = Math.max(1.0e-12, random.nextDouble());
    double u2 = random.nextDouble();
    return Math.sqrt(-2.0 * StrictMath.log(u1)) * cosineOfTurns(u2);
  }

  /**
   * Returns the cosine of an angle given in full turns, from 0 to 1.
   *
   * <p>It has the same digits on every CPU, like {@link StrictMath#cos}, which would create an
   * array on every call. The polynomials are those of fdlibm for angles up to an eighth of a turn.
   */
  static double cosineOfTurns(final double turns) {
    int quarter = (int) (4.0 * turns + 0.5);
    double x = (4.0 * turns - quarter) * (0.5 * Math.PI);
    double z = x * x;
    if ((quarter & 1) == 0) {
      double tail = -1.1359647557788195e-11;
      tail = 2.087572321298175e-09 + z * tail;
      tail = -2.7557314351390663e-07 + z * tail;
      tail = 2.480158728947673e-05 + z * tail;
      tail = -0.001388888888887411 + z * tail;
      tail = 0.0416666666666666 + z * tail;
      double cosine = 1.0 - (0.5 * z - z * z * tail);
      return (quarter & 2) == 0 ? cosine : -cosine;
    }
    double tail = 1.58969099521155e-10;
    tail = -2.5050760253406863e-08 + z * tail;
    tail = 2.7557313707070068e-06 + z * tail;
    tail = -0.0001984126982985795 + z * tail;
    tail = 0.00833333333332249 + z * tail;
    tail = -0.16666666666666632 + z * tail;
    double sine = x + x * z * tail;
    return (quarter & 2) == 0 ? -sine : sine;
  }

  private static double rotateByConjugateX(
      final double qw,
      final double qx,
      final double qy,
      final double qz,
      final double vx,
      final double vy,
      final double vz) {
    double r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
    double r10 = 2.0 * (qx * qy + qw * qz);
    double r20 = 2.0 * (qx * qz - qw * qy);
    return r00 * vx + r10 * vy + r20 * vz;
  }

  private static double rotateByConjugateY(
      final double qw,
      final double qx,
      final double qy,
      final double qz,
      final double vx,
      final double vy,
      final double vz) {
    double r01 = 2.0 * (qx * qy - qw * qz);
    double r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
    double r21 = 2.0 * (qy * qz + qw * qx);
    return r01 * vx + r11 * vy + r21 * vz;
  }

  private static double rotateByConjugateZ(
      final double qw,
      final double qx,
      final double qy,
      final double qz,
      final double vx,
      final double vy,
      final double vz) {
    double r02 = 2.0 * (qx * qz + qw * qy);
    double r12 = 2.0 * (qy * qz - qw * qx);
    double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
    return r02 * vx + r12 * vy + r22 * vz;
  }
}
