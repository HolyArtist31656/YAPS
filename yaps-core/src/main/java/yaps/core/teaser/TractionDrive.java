// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import yaps.core.drivetrain.AnisotropicFrictionCircleTireModel;
import yaps.core.drivetrain.SwerveWheelPreset;
import yaps.core.drivetrain.TireForceResult;

/**
 * Drives a captured robot with four steered wheels, as far as they grip.
 *
 * <p>As in the built-in robots of YAPS, the wheel geoms have no friction and the tire forces act as
 * a wrench on the chassis. Each wheel on the carpet carries a quarter of the weight. Weight
 * transfer is left out.
 */
final class TractionDrive {

  /** Distance of the wheels from the middle of the robot along X and Y. */
  static final double WHEEL_OFFSET_METERS = 0.27;

  static final double WHEEL_RADIUS_METERS = 0.0508;

  private static final double GRAVITY = 9.80665;

  /** Time in which a wheel with enough grip closes most of a velocity error. */
  private static final double RESPONSE_SECONDS = 0.05;

  /** A wheel higher than this has no grip. */
  private static final double LIFTED_METERS = 0.006;

  private final TeaserSimulation simulation;
  private final int body;
  private final double massKilograms;
  private final double centerHeightMeters;
  private final AnisotropicFrictionCircleTireModel tire =
      new AnisotropicFrictionCircleTireModel(SwerveWheelPreset.BILLET_BLUE_NITRILE);
  private final TireForceResult grip = new TireForceResult();
  private double forceX;
  private double forceY;

  /**
   * @param body body index of a chassis whose frame is on the carpet, below its center of mass
   * @param massKilograms mass of the whole robot
   * @param centerHeightMeters height of the center of mass of the chassis
   */
  TractionDrive(
      final TeaserSimulation simulation,
      final int body,
      final double massKilograms,
      final double centerHeightMeters) {
    this.simulation = simulation;
    this.body = body;
    this.massKilograms = massKilograms;
    this.centerHeightMeters = centerHeightMeters;
  }

  double forceX() {
    return forceX;
  }

  double forceY() {
    return forceY;
  }

  /** Applies the tire forces for the next step toward a velocity on the field without turning. */
  void drive(final double targetVx, final double targetVy) {
    double[] state = simulation.state(body);
    double[] center = rotate(state, 0.0, 0.0, centerHeightMeters);
    double[] ahead = rotate(state, 1.0, 0.0, 0.0);
    double headingLength = Math.hypot(ahead[0], ahead[1]);
    double headingX = ahead[0] / headingLength;
    double headingY = ahead[1] / headingLength;
    double load = 0.25 * massKilograms * GRAVITY;
    double gain = 0.25 * massKilograms / RESPONSE_SECONDS;
    forceX = 0.0;
    forceY = 0.0;
    double torqueX = 0.0;
    double torqueY = 0.0;
    double torqueZ = 0.0;
    for (int wheel = 0; wheel < 4; wheel++) {
      double[] arm =
          rotate(
              state,
              (wheel & 1) == 0 ? WHEEL_OFFSET_METERS : -WHEEL_OFFSET_METERS,
              (wheel & 2) == 0 ? WHEEL_OFFSET_METERS : -WHEEL_OFFSET_METERS,
              0.0);
      if (state[2] + arm[2] > LIFTED_METERS) {
        continue;
      }
      double demandX = gain * (targetVx - (state[7] + state[11] * arm[2] - state[12] * arm[1]));
      double demandY = gain * (targetVy - (state[8] + state[12] * arm[0] - state[10] * arm[2]));
      tire.limitToStaticGrip(
          load,
          demandX * headingX + demandY * headingY,
          demandY * headingX - demandX * headingY,
          grip);
      double along = grip.longitudinalForceNewtons();
      double across = grip.lateralForceNewtons();
      double wheelX = along * headingX - across * headingY;
      double wheelY = along * headingY + across * headingX;
      forceX += wheelX;
      forceY += wheelY;
      torqueX -= (arm[2] - center[2]) * wheelY;
      torqueY += (arm[2] - center[2]) * wheelX;
      torqueZ += (arm[0] - center[0]) * wheelY - (arm[1] - center[1]) * wheelX;
    }
    simulation.bridge().setBodyWrench(body, forceX, forceY, 0.0, torqueX, torqueY, torqueZ);
  }

  /** Turns a vector from the frame of a body, given by its state, into the axes of the field. */
  static double[] rotate(final double[] state, final double x, final double y, final double z) {
    double qw = state[3];
    double qx = state[4];
    double qy = state[5];
    double qz = state[6];
    return new double[] {
      (1.0 - 2.0 * (qy * qy + qz * qz)) * x
          + 2.0 * (qx * qy - qw * qz) * y
          + 2.0 * (qx * qz + qw * qy) * z,
      2.0 * (qx * qy + qw * qz) * x
          + (1.0 - 2.0 * (qx * qx + qz * qz)) * y
          + 2.0 * (qy * qz - qw * qx) * z,
      2.0 * (qx * qz - qw * qy) * x
          + 2.0 * (qy * qz + qw * qx) * y
          + (1.0 - 2.0 * (qx * qx + qy * qy)) * z
    };
  }
}
