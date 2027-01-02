// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import java.util.Arrays;
import java.util.List;
import yaps.core.field.ArenaFieldConfig;

/**
 * Shares the weight of a robot between its wheels on uneven ground.
 *
 * <p>The wheels are equal springs under a stiff chassis. They can push but not pull. The chassis
 * rises, pitches and rolls until the wheels carry the weight where it presses down.
 */
final class RampContact {

  private static final int MAX_ITERATIONS = 40;

  /** Keeps the solve stable when only two wheels touch. It does not change the result. */
  private static final double DAMPING = 1.0e-6;

  /** Error of the balance that is still accepted, as a fraction of the weight. */
  private static final double TOLERANCE = 1.0e-9;

  /**
   * Harder wheels are treated like this one, in newtons per meter. It gives way by less than half a
   * millimeter under a whole robot.
   */
  private static final double STIFFEST = 1.0e6;

  private final double spacing;
  private final double halfTrack;
  private final double stiffness;

  // Rise at the middle, and the extra rise at the front axle and at the left wheels.
  private final double[] rise = new double[3];
  private final double[] trial = new double[3];
  private final double[] gradient = new double[3];
  private final double[] change = new double[3];
  private final double[] trialGradient = new double[3];

  /**
   * Creates the springs.
   *
   * @param axleSpacingMeters distance from the middle axle to the other two
   * @param halfTrackMeters distance of the wheels from the middle of the robot
   * @param stiffnessNewtonsPerMeter stiffness of one wheel and the ground under it
   */
  RampContact(
      final double axleSpacingMeters,
      final double halfTrackMeters,
      final double stiffnessNewtonsPerMeter) {
    requirePositive("axleSpacingMeters", axleSpacingMeters);
    requirePositive("halfTrackMeters", halfTrackMeters);
    requirePositive("stiffnessNewtonsPerMeter", stiffnessNewtonsPerMeter);
    spacing = axleSpacingMeters;
    halfTrack = halfTrackMeters;
    stiffness = Math.min(stiffnessNewtonsPerMeter, STIFFEST);
  }

  private static void requirePositive(final String name, final double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      throw new IllegalArgumentException(name + " must be finite and above 0, but is " + value);
    }
  }

  /**
   * Returns the distance from a wheel to the nearest ramp, along the slope's normal or from its
   * crest. Negative means that the wheel is pressed into it.
   *
   * @return infinity if no ramp is below the wheel
   */
  static double rampClearance(
      final List<ArenaFieldConfig.FieldRamp> ramps,
      final double wheelRadius,
      final double hubX,
      final double hubY,
      final double hubZ) {
    double nearest = Double.POSITIVE_INFINITY;
    for (int i = 0; i < ramps.size(); i++) {
      ArenaFieldConfig.FieldRamp ramp = ramps.get(i);
      if (Math.abs(hubY - ramp.centerYMeters()) >= 0.5 * ramp.widthYMeters()) {
        continue;
      }
      double halfLength = 0.5 * ramp.lengthXMeters();
      double crest = ramp.crestHeightMeters();
      double face = Math.hypot(halfLength, crest);
      double fromCrest = Math.abs(hubX - ramp.centerXMeters());
      double aboveCrest = hubZ - crest;
      double downFace = (fromCrest * halfLength - aboveCrest * crest) / face;
      if (downFace > face) {
        continue; // Past the foot of the ramp, on the carpet.
      }
      double distance =
          downFace < 0.0
              ? Math.hypot(fromCrest, aboveCrest)
              : (fromCrest * crest + aboveCrest * halfLength) / face;
      nearest = Math.min(nearest, distance - wheelRadius);
    }
    return nearest;
  }

  /**
   * Shares the weight.
   *
   * @param weight weight of the robot in newtons
   * @param pressX where the weight presses down, forward of the middle axle in meters
   * @param pressY the same to the left of the middle
   * @param gaps distance from each wheel to the ground when the chassis stands anywhere: front,
   *     middle and rear wheel on the left, then on the right
   * @param loads receives the load of each wheel in newtons, in the same order
   */
  void share(
      final double weight,
      final double pressX,
      final double pressY,
      final double[] gaps,
      final double[] loads) {
    // Beyond its wheels the robot tips over. Stay just inside, so that a balance exists.
    double x = Math.clamp(pressX / spacing, -0.999, 0.999);
    double y = Math.clamp(pressY / halfTrack, -0.999, 0.999);
    double squash = weight / stiffness;
    double mean = 0.0;
    for (double gap : gaps) {
      mean += gap / gaps.length;
    }
    rise[0] = mean + squash / gaps.length;
    rise[1] = 0.0;
    rise[2] = 0.0;
    double error = imbalance(rise, squash, x, y, gaps, gradient);
    for (int i = 0; i < MAX_ITERATIONS && error > TOLERANCE * squash; i++) {
      newtonStep(gaps);
      double scale = 1.0;
      double energy = energy(rise, squash, x, y, gaps);
      do {
        for (int k = 0; k < 3; k++) {
          trial[k] = rise[k] - scale * change[k];
        }
        scale *= 0.5;
        // Even if no step helps, take the smallest one. Stopping there can leave wrong loads.
      } while (scale > 1.0e-6 && energy(trial, squash, x, y, gaps) > energy);
      System.arraycopy(trial, 0, rise, 0, 3);
      error = imbalance(rise, squash, x, y, gaps, trialGradient);
      System.arraycopy(trialGradient, 0, gradient, 0, 3);
    }
    double sum = 0.0;
    for (int i = 0; i < gaps.length; i++) {
      loads[i] = squashOf(rise, i, gaps);
      sum += loads[i];
    }
    if (!(sum > 0.0)) {
      Arrays.fill(loads, 0.0);
      return;
    }
    for (int i = 0; i < gaps.length; i++) {
      loads[i] *= weight / sum;
    }
  }

  private static double axle(final int wheel) {
    return 1.0 - wheel % 3;
  }

  private static double side(final int wheel) {
    return wheel < 3 ? 1.0 : -1.0;
  }

  private static double squashOf(final double[] at, final int wheel, final double[] gaps) {
    return Math.max(0.0, at[0] + axle(wheel) * at[1] + side(wheel) * at[2] - gaps[wheel]);
  }

  private static double energy(
      final double[] at, final double squash, final double x, final double y, final double[] gaps) {
    double sum = -squash * (at[0] + x * at[1] + y * at[2]);
    for (int i = 0; i < gaps.length; i++) {
      double pressed = squashOf(at, i, gaps);
      sum += 0.5 * pressed * pressed;
    }
    return sum;
  }

  /** Writes the missing force and torques, and returns the largest one. */
  private static double imbalance(
      final double[] at,
      final double squash,
      final double x,
      final double y,
      final double[] gaps,
      final double[] out) {
    out[0] = -squash;
    out[1] = -squash * x;
    out[2] = -squash * y;
    for (int i = 0; i < gaps.length; i++) {
      double pressed = squashOf(at, i, gaps);
      out[0] += pressed;
      out[1] += axle(i) * pressed;
      out[2] += side(i) * pressed;
    }
    return Math.max(Math.abs(out[0]), Math.max(Math.abs(out[1]), Math.abs(out[2])));
  }

  /** Solves the 3 by 3 system of the wheels that touch for the next change of the rise. */
  private void newtonStep(final double[] gaps) {
    double a00 = DAMPING;
    double a11 = DAMPING;
    double a22 = DAMPING;
    double a01 = 0.0;
    double a02 = 0.0;
    double a12 = 0.0;
    for (int i = 0; i < gaps.length; i++) {
      if (squashOf(rise, i, gaps) > 0.0) {
        double u = axle(i);
        double v = side(i);
        a00 += 1.0;
        a11 += u * u;
        a22 += 1.0;
        a01 += u;
        a02 += v;
        a12 += u * v;
      }
    }
    double c00 = a11 * a22 - a12 * a12;
    double c01 = a02 * a12 - a01 * a22;
    double c02 = a01 * a12 - a02 * a11;
    double determinant = a00 * c00 + a01 * c01 + a02 * c02;
    double c11 = a00 * a22 - a02 * a02;
    double c12 = a01 * a02 - a00 * a12;
    double c22 = a00 * a11 - a01 * a01;
    change[0] = (c00 * gradient[0] + c01 * gradient[1] + c02 * gradient[2]) / determinant;
    change[1] = (c01 * gradient[0] + c11 * gradient[1] + c12 * gradient[2]) / determinant;
    change[2] = (c02 * gradient[0] + c12 * gradient[1] + c22 * gradient[2]) / determinant;
  }
}
