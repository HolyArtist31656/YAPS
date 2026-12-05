// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

import java.lang.foreign.Arena;
import java.lang.foreign.FunctionDescriptor;
import java.lang.foreign.Linker;
import java.lang.foreign.MemoryLayout;
import java.lang.foreign.MemorySegment;
import java.lang.foreign.StructLayout;
import java.lang.foreign.SymbolLookup;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;
import java.nio.file.Path;
import java.util.Objects;
import yaps.core.config.SimulationWorldConfig;
import yaps.spi.PhysicsKernelBackend;

/**
 * Zero-allocation Java 25 Foreign Function and Memory (FFM) bridge to the flat C99 YAPS physics
 * kernel ABI ({@code yaps_physics_abi.h}).
 *
 * <p>Command and state snapshot buffers are pre-allocated once in a confined off-heap {@link Arena}
 * so hot-loop {@link #step(double)} invocations perform zero heap allocations and never use {@code
 * Linker.Option.critical} on multi-substep solves.
 */
public final class NativePhysicsBridge implements PhysicsKernelBackend {

  private static final int STATUS_OK = 0;
  private static final int STATUS_NON_FINITE_INPUT = 2;

  private static final StructLayout WORLD_CONFIG_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_DOUBLE.withName("gravity_z_meters_per_sec_sq"),
          ValueLayout.JAVA_DOUBLE.withName("substep_seconds"),
          ValueLayout.JAVA_LONG.withName("deterministic_seed"),
          ValueLayout.JAVA_INT.withName("max_bodies"),
          ValueLayout.JAVA_INT.withName("max_actuators"));

  private static final StructLayout ACTUATOR_COMMAND_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_INT.withName("actuator_id"),
          ValueLayout.JAVA_INT.withName("control_mode"),
          ValueLayout.JAVA_DOUBLE.withName("command_value"),
          ValueLayout.JAVA_DOUBLE.withName("bus_voltage_volts"));

  private static final StructLayout BODY_STATE_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_INT.withName("body_id"),
          ValueLayout.JAVA_INT.withName("contact_flags"),
          ValueLayout.JAVA_DOUBLE.withName("position_x_meters"),
          ValueLayout.JAVA_DOUBLE.withName("position_y_meters"),
          ValueLayout.JAVA_DOUBLE.withName("position_z_meters"),
          ValueLayout.JAVA_DOUBLE.withName("quaternion_w"),
          ValueLayout.JAVA_DOUBLE.withName("quaternion_x"),
          ValueLayout.JAVA_DOUBLE.withName("quaternion_y"),
          ValueLayout.JAVA_DOUBLE.withName("quaternion_z"),
          ValueLayout.JAVA_DOUBLE.withName("linear_velocity_x_mps"),
          ValueLayout.JAVA_DOUBLE.withName("linear_velocity_y_mps"),
          ValueLayout.JAVA_DOUBLE.withName("linear_velocity_z_mps"),
          ValueLayout.JAVA_DOUBLE.withName("angular_velocity_x_rps"),
          ValueLayout.JAVA_DOUBLE.withName("angular_velocity_y_rps"),
          ValueLayout.JAVA_DOUBLE.withName("angular_velocity_z_rps"));

  private static final StructLayout STEP_STATS_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_LONG.withName("total_substeps_executed"),
          ValueLayout.JAVA_DOUBLE.withName("simulated_time_seconds"),
          ValueLayout.JAVA_INT.withName("active_contact_count"),
          ValueLayout.JAVA_INT.withName("solver_iterations_used"));

  private static final long ACTUATOR_STRIDE = ACTUATOR_COMMAND_LAYOUT.byteSize();
  private static final long BODY_STATE_STRIDE = BODY_STATE_LAYOUT.byteSize();

  private final Arena arena;
  private final MethodHandle loadMjcfHandle;
  private final MethodHandle worldDestroyHandle;
  private final MethodHandle worldStepHandle;
  private final MethodHandle setBodyWrenchHandle;
  private final MethodHandle setBodyPoseHandle;
  private final MethodHandle setBodyVelocityHandle;
  private final MemorySegment worldHandle;
  private final MemorySegment commandBuffer;
  private final MemorySegment bodyStateBuffer;
  private final MemorySegment bodyCountSegment;
  private final MemorySegment stepStatsSegment;
  private final boolean mujocoEnabled;
  private final int maxBodies;
  private final int maxActuators;

  private int pendingCommandCount;
  private int lastBodyCount;
  private int lastActiveContactCount;
  private long totalSubstepsExecuted;
  private double simulatedTimeSeconds;
  private boolean closed;

  private NativePhysicsBridge(
      final Arena arena,
      final MethodHandle loadMjcfHandle,
      final MethodHandle worldDestroyHandle,
      final MethodHandle worldStepHandle,
      final MethodHandle setBodyWrenchHandle,
      final MethodHandle setBodyPoseHandle,
      final MethodHandle setBodyVelocityHandle,
      final MemorySegment worldHandle,
      final boolean mujocoEnabled,
      final SimulationWorldConfig config) {
    this.arena = arena;
    this.loadMjcfHandle = loadMjcfHandle;
    this.worldDestroyHandle = worldDestroyHandle;
    this.worldStepHandle = worldStepHandle;
    this.setBodyWrenchHandle = setBodyWrenchHandle;
    this.setBodyPoseHandle = setBodyPoseHandle;
    this.setBodyVelocityHandle = setBodyVelocityHandle;
    this.worldHandle = worldHandle;
    this.mujocoEnabled = mujocoEnabled;
    this.maxBodies = config.maxBodies();
    this.maxActuators = config.maxActuators();
    this.commandBuffer =
        arena.allocate(ACTUATOR_COMMAND_LAYOUT, Math.max(1, config.maxActuators()));
    this.bodyStateBuffer = arena.allocate(BODY_STATE_LAYOUT, config.maxBodies());
    this.bodyCountSegment = arena.allocate(ValueLayout.JAVA_INT);
    this.stepStatsSegment = arena.allocate(STEP_STATS_LAYOUT);
  }

  /**
   * Loads the YAPS native shared library and creates an isolated deterministic physics world.
   *
   * @param libraryPath filesystem path to {@code libyaps_native.so}, {@code .dylib}, or {@code
   *     .dll}
   * @param config validated immutable world configuration
   * @return open {@link NativePhysicsBridge} instance owning its confined native arena
   * @throws IllegalStateException if native library lookup or world initialization fails
   */
  @SuppressWarnings("restricted")
  public static NativePhysicsBridge open(
      final Path libraryPath, final SimulationWorldConfig config) {
    Objects.requireNonNull(libraryPath, "libraryPath");
    Objects.requireNonNull(config, "config");

    final Arena arena = Arena.ofConfined();
    try {
      final SymbolLookup lookup = SymbolLookup.libraryLookup(libraryPath, arena);
      final Linker linker = Linker.nativeLinker();

      final MethodHandle isMujocoHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_backend_is_mujoco_enabled"),
              FunctionDescriptor.of(ValueLayout.JAVA_INT));

      final MethodHandle createHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_create"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.ADDRESS));

      final MethodHandle loadMjcfHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_load_mjcf"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.ADDRESS));

      final MethodHandle destroyHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_destroy"),
              FunctionDescriptor.ofVoid(ValueLayout.ADDRESS));

      // Never pass Linker.Option.critical() on yaps_world_step so JVM safepoints remain responsive.
      final MethodHandle setBodyWrenchHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_set_body_wrench"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE));

      final MethodHandle setBodyPoseHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_set_body_pose"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_BYTE));

      final MethodHandle stepHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_step"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.ADDRESS));

      final boolean mujocoEnabled = ((int) isMujocoHandle.invokeExact()) != 0;

      final MemorySegment configSegment = arena.allocate(WORLD_CONFIG_LAYOUT);
      configSegment.set(ValueLayout.JAVA_DOUBLE, 0L, config.gravityMetersPerSecondSquared());
      configSegment.set(ValueLayout.JAVA_DOUBLE, 8L, config.substepSeconds());
      configSegment.set(ValueLayout.JAVA_LONG, 16L, config.deterministicSeed());
      configSegment.set(ValueLayout.JAVA_INT, 24L, config.maxBodies());
      configSegment.set(ValueLayout.JAVA_INT, 28L, config.maxActuators());

      final MemorySegment outWorldPtr = arena.allocate(ValueLayout.ADDRESS);
      final int status = (int) createHandle.invokeExact(configSegment, outWorldPtr);
      if (status != STATUS_OK) {
        throw new IllegalStateException("yaps_world_create failed with status code " + status);
      }

      final MemorySegment worldHandle = outWorldPtr.get(ValueLayout.ADDRESS, 0L);
      final MethodHandle setBodyVelocityHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_set_body_velocity"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE));
      return new NativePhysicsBridge(
          arena,
          loadMjcfHandle,
          destroyHandle,
          stepHandle,
          setBodyWrenchHandle,
          setBodyPoseHandle,
          setBodyVelocityHandle,
          worldHandle,
          mujocoEnabled,
          config);
    } catch (final Throwable t) {
      arena.close();
      if (t instanceof RuntimeException runtimeException) {
        throw runtimeException;
      }
      throw new IllegalStateException("Failed to initialize YAPS native physics bridge", t);
    }
  }

  /**
   * Returns whether the loaded native library is linked against the live MuJoCo physics kernel.
   *
   * @return {@code true} if MuJoCo is active, {@code false} in standalone stub mode
   */
  public boolean isMujocoEnabled() {
    return mujocoEnabled;
  }

  /**
   * Loads an MJCF XML scene description into the native MuJoCo world.
   *
   * @param mjcfXml non-blank MJCF XML string
   * @throws IllegalArgumentException if {@code mjcfXml} is blank
   * @throws IllegalStateException if compilation fails or the bridge is closed
   */
  public void loadMjcf(final String mjcfXml) {
    ensureOpen();
    Objects.requireNonNull(mjcfXml, "mjcfXml");
    if (mjcfXml.isBlank()) {
      throw new IllegalArgumentException("mjcfXml must not be blank");
    }
    try (Arena callArena = Arena.ofConfined()) {
      final MemorySegment xmlSegment = callArena.allocateFrom(mjcfXml);
      final int status = (int) loadMjcfHandle.invokeExact(worldHandle, xmlSegment);
      if (status != STATUS_OK) {
        throw new IllegalStateException("yaps_world_load_mjcf failed with status code " + status);
      }
      lastBodyCount = 0;
      lastActiveContactCount = 0;
      totalSubstepsExecuted = 0;
      simulatedTimeSeconds = 0.0;
    } catch (final Throwable t) {
      if (t instanceof RuntimeException runtimeException) {
        throw runtimeException;
      }
      throw new IllegalStateException("Unexpected error invoking yaps_world_load_mjcf", t);
    }
  }

  /**
   * Queues an actuator command in the pre-allocated off-heap command buffer for the next step.
   *
   * @param actuatorId stable actuator identifier
   * @param controlMode actuator control mode code
   * @param commandValue mode-specific SI setpoint
   * @param busVoltageVolts local ESC bus voltage in volts
   * @throws IllegalStateException if the bridge is closed or actuator capacity is exceeded
   */
  public void queueActuatorCommand(
      final int actuatorId,
      final int controlMode,
      final double commandValue,
      final double busVoltageVolts) {
    ensureOpen();
    if (pendingCommandCount >= maxActuators) {
      throw new IllegalStateException("Actuator command capacity exceeded: " + maxActuators);
    }
    final long offset = pendingCommandCount * ACTUATOR_STRIDE;
    commandBuffer.set(ValueLayout.JAVA_INT, offset, actuatorId);
    commandBuffer.set(ValueLayout.JAVA_INT, offset + 4L, controlMode);
    commandBuffer.set(ValueLayout.JAVA_DOUBLE, offset + 8L, commandValue);
    commandBuffer.set(ValueLayout.JAVA_DOUBLE, offset + 16L, busVoltageVolts);
    pendingCommandCount++;
  }

  /**
   * Returns the cumulative simulated time in seconds reported by the native physics kernel.
   *
   * @return simulated time in seconds
   */
  public double simulatedTimeSeconds() {
    return simulatedTimeSeconds;
  }

  /**
   * Returns the number of dynamic body snapshots written during the most recent step.
   *
   * @return snapshot count
   */
  public int bodyCount() {
    return lastBodyCount;
  }

  /**
   * Returns the active contact count reported by the solver during the most recent step.
   *
   * @return active contact count
   */
  public int activeContactCount() {
    return lastActiveContactCount;
  }

  /**
   * Reads an immutable 6-DoF rigid-body snapshot from the off-heap state buffer.
   *
   * @param index zero-based snapshot index in {@code [0, bodyCount())}
   * @return immutable rigid-body kinematic snapshot
   * @throws IndexOutOfBoundsException if {@code index} is out of range
   */
  public RigidBodySnapshot readBodySnapshot(final int index) {
    ensureOpen();
    if (index < 0 || index >= lastBodyCount) {
      throw new IndexOutOfBoundsException(
          "Body snapshot index " + index + " out of bounds for count " + lastBodyCount);
    }
    final long offset = index * BODY_STATE_STRIDE;
    return new RigidBodySnapshot(
        bodyStateBuffer.get(ValueLayout.JAVA_INT, offset),
        bodyStateBuffer.get(ValueLayout.JAVA_INT, offset + 4L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 8L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 16L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 24L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 32L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 40L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 48L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 56L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 64L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 72L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 80L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 88L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 96L),
        bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, offset + 104L));
  }

  @Override
  public String backendName() {
    return "mujoco";
  }

  /**
   * Applies an external world-frame spatial wrench to a dynamic MuJoCo body before the next step.
   *
   * @param bodyIndex 0-based dynamic body index
   * @param forceXN world-frame force along +X in newtons
   * @param forceYN world-frame force along +Y in newtons
   * @param forceZN world-frame force along +Z in newtons
   * @param torqueXNm world-frame torque about +X in newton-meters
   * @param torqueYNm world-frame torque about +Y in newton-meters
   * @param torqueZNm world-frame torque about +Z in newton-meters
   */
  public void setBodyWrench(
      final int bodyIndex,
      final double forceXN,
      final double forceYN,
      final double forceZN,
      final double torqueXNm,
      final double torqueYNm,
      final double torqueZNm) {
    ensureOpen();
    if (bodyIndex < 0) {
      throw new IllegalArgumentException("bodyIndex must be >= 0");
    }
    try {
      int status =
          (int)
              setBodyWrenchHandle.invokeExact(
                  worldHandle,
                  bodyIndex,
                  forceXN,
                  forceYN,
                  forceZN,
                  torqueXNm,
                  torqueYNm,
                  torqueZNm);
      if (status != 0) {
        throw new IllegalStateException("yaps_world_set_body_wrench failed with status " + status);
      }
    } catch (Throwable ex) {
      throw new IllegalStateException("Failed to invoke yaps_world_set_body_wrench", ex);
    }
  }

  /**
   * Teleports a free-joint rigid body in the native MuJoCo world and optionally zeroes velocity.
   *
   * @param bodyIndex zero-based dynamic body index
   * @param posXMeters world X position in meters
   * @param posYMeters world Y position in meters
   * @param posZMeters world Z position in meters
   * @param quatW quaternion W component
   * @param quatX quaternion X component
   * @param quatY quaternion Y component
   * @param quatZ quaternion Z component
   * @param zeroVelocity whether to zero linear and angular velocity
   */
  public void setBodyPose(
      final int bodyIndex,
      final double posXMeters,
      final double posYMeters,
      final double posZMeters,
      final double quatW,
      final double quatX,
      final double quatY,
      final double quatZ,
      final boolean zeroVelocity) {
    ensureOpen();
    if (bodyIndex < 0) {
      throw new IllegalArgumentException("bodyIndex must be >= 0");
    }
    try {
      int status =
          (int)
              setBodyPoseHandle.invokeExact(
                  worldHandle,
                  bodyIndex,
                  posXMeters,
                  posYMeters,
                  posZMeters,
                  quatW,
                  quatX,
                  quatY,
                  quatZ,
                  (byte) (zeroVelocity ? 1 : 0));
      if (status != 0) {
        throw new IllegalStateException("yaps_world_set_body_pose failed with status " + status);
      }
    } catch (Throwable ex) {
      throw new IllegalStateException("Failed to invoke yaps_world_set_body_pose", ex);
    }
  }

  @Override
  public void step(final double stepSeconds) {
    ensureOpen();
    if (!Double.isFinite(stepSeconds) || stepSeconds <= 0.0) {
      throw new IllegalArgumentException("stepSeconds must be finite and positive");
    }
    final int commandCount = pendingCommandCount;
    pendingCommandCount = 0;

    final int status;
    try {
      status =
          (int)
              worldStepHandle.invokeExact(
                  worldHandle,
                  stepSeconds,
                  commandBuffer,
                  commandCount,
                  bodyStateBuffer,
                  maxBodies,
                  bodyCountSegment,
                  stepStatsSegment);
    } catch (final Throwable t) {
      throw new IllegalStateException("Unexpected error invoking yaps_world_step", t);
    }

    if (status == STATUS_NON_FINITE_INPUT) {
      throw new IllegalArgumentException(
          "Native physics kernel rejected non-finite input (status " + status + ")");
    }
    if (status != STATUS_OK) {
      throw new IllegalStateException("yaps_world_step failed with status code " + status);
    }

    lastBodyCount = bodyCountSegment.get(ValueLayout.JAVA_INT, 0L);
    totalSubstepsExecuted = stepStatsSegment.get(ValueLayout.JAVA_LONG, 0L);
    simulatedTimeSeconds = stepStatsSegment.get(ValueLayout.JAVA_DOUBLE, 8L);
    lastActiveContactCount = stepStatsSegment.get(ValueLayout.JAVA_INT, 16L);
  }

  @Override
  public long totalSubstepsExecuted() {
    return totalSubstepsExecuted;
  }

  @Override
  public void close() {
    if (closed) {
      return;
    }
    closed = true;
    try {
      worldDestroyHandle.invokeExact(worldHandle);
    } catch (final Throwable t) {
      throw new IllegalStateException("Unexpected error invoking yaps_world_destroy", t);
    } finally {
      arena.close();
    }
  }

  private void ensureOpen() {
    if (closed) {
      throw new IllegalStateException("NativePhysicsBridge has been closed");
    }
  }

  /**
   * Sets body velocity.
   *
   * @param bodyIndex body index
   * @param vx vx
   * @param vy vy
   * @param vz vz
   * @param wx wx
   * @param wy wy
   * @param wz wz
   */
  public void setBodyVelocity(
      final int bodyIndex,
      final double vx,
      final double vy,
      final double vz,
      final double wx,
      final double wy,
      final double wz) {
    ensureOpen();
    if (bodyIndex < 0) throw new IllegalArgumentException("bodyIndex must be >= 0");
    try {
      int st =
          (int) setBodyVelocityHandle.invokeExact(worldHandle, bodyIndex, vx, vy, vz, wx, wy, wz);
      if (st != 0) throw new IllegalStateException("yaps_world_set_body_velocity failed: " + st);
    } catch (Throwable ex) {
      throw new IllegalStateException("Failed to invoke yaps_world_set_body_velocity", ex);
    }
  }
}
