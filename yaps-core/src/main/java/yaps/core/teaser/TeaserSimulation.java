// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.teaser;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import org.jspecify.annotations.Nullable;
import yaps.core.nativebridge.NativePhysicsBridge;
import yaps.core.nativebridge.PhysicsKernelConfig;

/** A scene that runs in MuJoCo and is sampled at a fixed rate. */
final class TeaserSimulation implements AutoCloseable {

  /** Both 60 Hz and 240 Hz are a whole number of these steps, so no frame is between two. */
  static final double STEP_SECONDS = 1.0 / 960.0;

  private final NativePhysicsBridge bridge;
  private final PositionLayout layout;
  private final List<TeaserFrame> frames = new ArrayList<>();
  private final double sampleHz;
  private final int stepsPerFrame;
  private final double[] bodyState = new double[NativePhysicsBridge.BODY_STATE_VALUES];

  TeaserSimulation(final Path nativeLibrary, final String mjcf, final double sampleHz) {
    this.sampleHz = sampleHz;
    this.stepsPerFrame = Math.toIntExact(Math.round(1.0 / (sampleHz * STEP_SECONDS)));
    if (Math.abs(stepsPerFrame * STEP_SECONDS * sampleHz - 1.0) > 1.0e-9) {
      throw new IllegalArgumentException(sampleHz + " Hz does not divide the physics rate");
    }
    this.bridge =
        NativePhysicsBridge.open(
            nativeLibrary,
            new PhysicsKernelConfig().withSubstepSeconds(STEP_SECONDS).withWorkerThreads(1));
    try {
      if (!bridge.isMujocoEnabled()) {
        throw new IllegalStateException(nativeLibrary + " was built without MuJoCo");
      }
      bridge.loadMjcf(mjcf);
      this.layout = new PositionLayout(mjcf, bridge);
    } catch (RuntimeException | Error ex) {
      bridge.close();
      throw ex;
    }
  }

  NativePhysicsBridge bridge() {
    return bridge;
  }

  PositionLayout layout() {
    return layout;
  }

  int stepsPerFrame() {
    return stepsPerFrame;
  }

  /** Returns the time of the next frame to record. */
  double frameTimeSeconds() {
    return frames.size() / sampleHz;
  }

  int body(final String name) {
    return requireIndex(bridge.bodyNames().indexOf(name), name);
  }

  int joint(final String name) {
    return requireIndex(bridge.jointNames().indexOf(name), name);
  }

  /** Sets an actuator until the next call. */
  void command(final String actuator, final double value) {
    bridge.queueActuatorCommand(
        requireIndex(bridge.actuatorNames().indexOf(actuator), actuator), 0, value, 12.0);
  }

  /** Returns the position, quaternion, velocity and spin of a body. The array is reused. */
  double[] state(final int body) {
    bridge.copyBodyState(body, bodyState);
    return bodyState;
  }

  /** Returns whether a body touched anything in the last step. */
  boolean isTouching(final int body) {
    return bridge.readBodySnapshot(body).contactFlags() != 0;
  }

  void step() {
    bridge.step(STEP_SECONDS);
  }

  /** Samples the current state. */
  void record(final @Nullable String event, final Map<String, Double> metrics) {
    frames.add(
        new TeaserFrame(
            frameTimeSeconds(), layout.read(bridge), event, new LinkedHashMap<>(metrics)));
  }

  /** Marks a frame that is already recorded. */
  void mark(final int frame, final String event) {
    TeaserFrame old = frames.get(frame);
    frames.set(frame, new TeaserFrame(old.timestampSeconds(), old.qpos(), event, old.metrics()));
  }

  /** Returns all frames, after checking that MuJoCo dropped no contacts on the way. */
  List<TeaserFrame> finish() {
    if (bridge.contactBufferFullWarnings() + bridge.constraintBufferFullWarnings() > 0) {
      throw new IllegalStateException("MuJoCo ran out of space and dropped contacts");
    }
    return List.copyOf(frames);
  }

  @Override
  public void close() {
    bridge.close();
  }

  private static int requireIndex(final int index, final String name) {
    if (index < 0) {
      throw new IllegalArgumentException("The scene has no '" + name + "'");
    }
    return index;
  }
}
