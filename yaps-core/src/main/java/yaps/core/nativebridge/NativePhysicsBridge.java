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
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import yaps.core.config.SimulationWorldConfig;
import yaps.core.scene.RobotModel;
import yaps.spi.PhysicsKernelBackend;

/**
 * Zero-allocation Java 25 Foreign Function and Memory (FFM) bridge to the flat C99 YAPS physics
 * kernel ABI ({@code yaps_physics_abi.h}).
 *
 * <p>Command and state snapshot buffers are pre-allocated once in a confined off-heap {@link Arena}
 * so hot-loop {@link #step(double)} invocations perform zero heap allocations and never use {@code
 * Linker.Option.critical} on multi-substep solves.
 *
 * <p>Body velocities are world-frame in both directions: linear velocity is that of the body frame
 * origin and angular velocity is expressed in world axes, so a {@link RigidBodySnapshot} velocity
 * can be passed back to {@link #setBodyVelocity} unchanged.
 */
public final class NativePhysicsBridge implements PhysicsKernelBackend {

  /** Number of doubles written by {@link #copyBodyState}. */
  public static final int BODY_STATE_VALUES = 13;

  /**
   * Longest step the native kernel accepts, {@code MAX_STEP_SECONDS} in yaps_mujoco_backend.cpp.
   */
  private static final double MAX_STEP_SECONDS = 10.0;

  /**
   * Mirrors {@code YAPS_ABI_VERSION} in {@code yaps_physics_abi.h}. Change both when a struct or a
   * function changes.
   */
  static final int ABI_VERSION = 3;

  /** Mirrors {@code YAPS_FLUID_VALUES} in {@code yaps_physics_abi.h}. */
  private static final int FLUID_VALUES = 12;

  private static final int STATUS_OK = 0;
  private static final int STATUS_INVALID_ARGUMENT = 1;
  private static final int STATUS_NON_FINITE_INPUT = 2;
  private static final int STATUS_CAPACITY_EXCEEDED = 5;
  private static final int STATUS_SOLVER_DIVERGED = 6;

  /** Mirrors {@code YAPS_LAST_ERROR_CAPACITY} in {@code yaps_physics_abi.h}. */
  private static final long LAST_ERROR_CAPACITY_BYTES = 1024L;

  private static final StructLayout WORLD_CONFIG_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_DOUBLE.withName("gravity_z_meters_per_sec_sq"),
          ValueLayout.JAVA_DOUBLE.withName("substep_seconds"),
          ValueLayout.JAVA_LONG.withName("deterministic_seed"),
          ValueLayout.JAVA_INT.withName("max_bodies"),
          ValueLayout.JAVA_INT.withName("max_actuators"),
          ValueLayout.JAVA_INT.withName("worker_threads"),
          ValueLayout.JAVA_INT.withName("reserved"));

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
          ValueLayout.JAVA_INT.withName("solver_iterations_used"),
          ValueLayout.JAVA_INT.withName("contact_buffer_full_warnings"),
          ValueLayout.JAVA_INT.withName("constraint_buffer_full_warnings"));

  private static final StructLayout JOINT_STATE_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_INT.withName("joint_id"),
          ValueLayout.JAVA_INT.withName("reserved"),
          ValueLayout.JAVA_DOUBLE.withName("position"),
          ValueLayout.JAVA_DOUBLE.withName("velocity"));

  private static final StructLayout MODEL_INFO_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_INT.withName("body_count"),
          ValueLayout.JAVA_INT.withName("joint_count"),
          ValueLayout.JAVA_INT.withName("scalar_joint_count"),
          ValueLayout.JAVA_INT.withName("actuator_count"));

  private static final StructLayout ACTUATOR_INFO_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.JAVA_INT.withName("joint_id"),
          ValueLayout.JAVA_INT.withName("is_motor"),
          ValueLayout.JAVA_DOUBLE.withName("gear"));

  static final StructLayout ROBOT_PLACEMENT_LAYOUT =
      MemoryLayout.structLayout(
          ValueLayout.ADDRESS.withName("mjcf_xml"),
          ValueLayout.ADDRESS.withName("asset_directory"),
          ValueLayout.ADDRESS.withName("root_body"),
          ValueLayout.ADDRESS.withName("name_prefix"),
          ValueLayout.JAVA_DOUBLE.withName("origin_x_m"),
          ValueLayout.JAVA_DOUBLE.withName("origin_y_m"),
          ValueLayout.JAVA_DOUBLE.withName("origin_z_m"),
          ValueLayout.JAVA_DOUBLE.withName("wheel_offset_x_m"),
          ValueLayout.JAVA_DOUBLE.withName("wheel_offset_y_m"),
          ValueLayout.JAVA_DOUBLE.withName("wheel_center_z_m"),
          ValueLayout.JAVA_DOUBLE.withName("wheel_radius_m"),
          ValueLayout.JAVA_DOUBLE.withName("middle_wheel_drop_m"));

  private static final int OBJECT_BODY = 0;
  private static final int OBJECT_JOINT = 1;
  private static final int OBJECT_ACTUATOR = 2;
  private static final int OBJECT_GEOM = 3;

  private static final long JOINT_STATE_STRIDE = JOINT_STATE_LAYOUT.byteSize();
  private static final long ACTUATOR_STRIDE = ACTUATOR_COMMAND_LAYOUT.byteSize();
  private static final long BODY_STATE_STRIDE = BODY_STATE_LAYOUT.byteSize();

  private final Arena arena;
  private final MethodHandle loadMjcfHandle;
  private final MethodHandle loadMjcfWithRobotHandle;
  private final MethodHandle modelInfoHandle;
  private final MethodHandle objectNameHandle;
  private final MethodHandle actuatorInfoHandle;
  private final MethodHandle massPropertiesHandle;
  private final MethodHandle findOverlapHandle;
  private final MethodHandle readJointStatesHandle;
  private final MethodHandle worldDestroyHandle;
  private final MethodHandle worldStepHandle;
  private final MethodHandle setBodyWrenchHandle;
  private final MethodHandle setBodyPoseHandle;
  private final MethodHandle setBodyVelocityHandle;
  private final MethodHandle readBodyStatesHandle;
  private final MethodHandle raycastBatchHandle;
  private final MethodHandle setBallLiftHandle;
  private final MethodHandle readFluidCoefficientsHandle;
  private final MethodHandle lastErrorHandle;
  private final MemorySegment worldHandle;
  private MemorySegment commandBuffer;
  private MemorySegment bodyStateBuffer;
  private MemorySegment jointStateBuffer;
  private final MemorySegment bodyCountSegment;
  private final MemorySegment stepStatsSegment;
  private final boolean mujocoEnabled;
  private int maxBodies;
  private int maxActuators;
  private int maxJoints;
  private List<String> bodyNames = List.of();
  private List<String> jointNames = List.of();
  private List<String> actuatorNames = List.of();

  private int pendingCommandCount;
  private int lastBodyCount;
  private int lastActiveContactCount;
  private int lastSolverIterationsUsed;
  private int contactBufferFullWarnings;
  private int constraintBufferFullWarnings;
  private boolean bodyStatesStale;
  private boolean diverged;
  private long totalSubstepsExecuted;
  private double simulatedTimeSeconds;
  private boolean closed;

  private NativePhysicsBridge(
      final Arena arena,
      final MethodHandle loadMjcfHandle,
      final MethodHandle loadMjcfWithRobotHandle,
      final MethodHandle modelInfoHandle,
      final MethodHandle objectNameHandle,
      final MethodHandle actuatorInfoHandle,
      final MethodHandle massPropertiesHandle,
      final MethodHandle findOverlapHandle,
      final MethodHandle readJointStatesHandle,
      final MethodHandle worldDestroyHandle,
      final MethodHandle worldStepHandle,
      final MethodHandle setBodyWrenchHandle,
      final MethodHandle setBodyPoseHandle,
      final MethodHandle setBodyVelocityHandle,
      final MethodHandle readBodyStatesHandle,
      final MethodHandle raycastBatchHandle,
      final MethodHandle setBallLiftHandle,
      final MethodHandle readFluidCoefficientsHandle,
      final MethodHandle lastErrorHandle,
      final MemorySegment worldHandle,
      final boolean mujocoEnabled,
      final PhysicsKernelConfig config) {
    this.arena = arena;
    this.loadMjcfHandle = loadMjcfHandle;
    this.loadMjcfWithRobotHandle = loadMjcfWithRobotHandle;
    this.modelInfoHandle = modelInfoHandle;
    this.objectNameHandle = objectNameHandle;
    this.actuatorInfoHandle = actuatorInfoHandle;
    this.massPropertiesHandle = massPropertiesHandle;
    this.findOverlapHandle = findOverlapHandle;
    this.readJointStatesHandle = readJointStatesHandle;
    this.worldDestroyHandle = worldDestroyHandle;
    this.worldStepHandle = worldStepHandle;
    this.setBodyWrenchHandle = setBodyWrenchHandle;
    this.setBodyPoseHandle = setBodyPoseHandle;
    this.setBodyVelocityHandle = setBodyVelocityHandle;
    this.readBodyStatesHandle = readBodyStatesHandle;
    this.raycastBatchHandle = raycastBatchHandle;
    this.setBallLiftHandle = setBallLiftHandle;
    this.readFluidCoefficientsHandle = readFluidCoefficientsHandle;
    this.lastErrorHandle = lastErrorHandle;
    this.worldHandle = worldHandle;
    this.mujocoEnabled = mujocoEnabled;
    this.maxBodies = config.maxBodies();
    this.maxActuators = config.maxActuators();
    this.commandBuffer =
        arena.allocate(ACTUATOR_COMMAND_LAYOUT, Math.max(1, config.maxActuators()));
    this.bodyStateBuffer = arena.allocate(BODY_STATE_LAYOUT, config.maxBodies());
    this.jointStateBuffer = arena.allocate(JOINT_STATE_LAYOUT);
    this.bodyCountSegment = arena.allocate(ValueLayout.JAVA_INT);
    this.stepStatsSegment = arena.allocate(STEP_STATS_LAYOUT);
  }

  /**
   * Loads the YAPS native shared library and creates an isolated deterministic physics world.
   *
   * @param libraryPath filesystem path to {@code libyaps_native.so}, {@code .dylib}, or {@code
   *     .dll}
   * @param config settings of the native kernel
   * @return open {@link NativePhysicsBridge} instance owning its confined native arena
   * @throws IllegalStateException if native library lookup or world initialization fails
   * @deprecated Use {@link #open(Path, PhysicsKernelConfig)}.
   */
  @Deprecated
  @SuppressWarnings("InlineMeSuggester") // @InlineMe would add a dependency.
  public static NativePhysicsBridge open(
      final Path libraryPath, final SimulationWorldConfig config) {
    return open(libraryPath, Objects.requireNonNull(config, "config").toPhysicsKernelConfig());
  }

  /**
   * Loads the YAPS native shared library and creates an isolated deterministic physics world.
   *
   * @param libraryPath filesystem path to {@code libyaps_native.so}, {@code .dylib}, or {@code
   *     .dll}
   * @param config validated immutable world configuration
   * @return open {@link NativePhysicsBridge} instance owning its confined native arena
   * @throws IllegalStateException if native library lookup or world initialization fails, or if the
   *     library belongs to another version of YAPS
   */
  @SuppressWarnings("restricted")
  public static NativePhysicsBridge open(final Path libraryPath, final PhysicsKernelConfig config) {
    Objects.requireNonNull(libraryPath, "libraryPath");
    Objects.requireNonNull(config, "config");

    final Arena arena = Arena.ofConfined();
    MethodHandle destroyOnFailure = null;
    MemorySegment createdWorld = MemorySegment.NULL;
    try {
      final SymbolLookup lookup = SymbolLookup.libraryLookup(libraryPath, arena);
      final Linker linker = Linker.nativeLinker();

      requireAbiVersion(libraryPath, readAbiVersion(lookup, linker));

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
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS));

      final boolean mujocoEnabled = ((int) isMujocoHandle.invokeExact()) != 0;

      final MemorySegment configSegment = arena.allocate(WORLD_CONFIG_LAYOUT);
      configSegment.set(ValueLayout.JAVA_DOUBLE, 0L, config.gravityMetersPerSecondSquared());
      configSegment.set(ValueLayout.JAVA_DOUBLE, 8L, config.substepSeconds());
      configSegment.set(ValueLayout.JAVA_LONG, 16L, config.deterministicSeed());
      configSegment.set(ValueLayout.JAVA_INT, 24L, config.maxBodies());
      configSegment.set(ValueLayout.JAVA_INT, 28L, config.maxActuators());
      configSegment.set(ValueLayout.JAVA_INT, 32L, config.workerThreads());

      final MemorySegment outWorldPtr = arena.allocate(ValueLayout.ADDRESS);
      final int status = (int) createHandle.invokeExact(configSegment, outWorldPtr);
      if (status != STATUS_OK) {
        throw new IllegalStateException("yaps_world_create failed with status code " + status);
      }

      final MemorySegment worldHandle = outWorldPtr.get(ValueLayout.ADDRESS, 0L);
      createdWorld = worldHandle;
      destroyOnFailure = destroyHandle;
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
      final MethodHandle readBodyStatesHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_read_body_states"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS));
      final MethodHandle raycastBatchHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_raycast_batch"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS));
      final MethodHandle setBallLiftHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_set_ball_lift"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.JAVA_DOUBLE,
                  ValueLayout.JAVA_DOUBLE));
      final MethodHandle readFluidCoefficientsHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_read_fluid_coefficients"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS));
      final MethodHandle lastErrorHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_last_error"),
              FunctionDescriptor.of(
                  ValueLayout.ADDRESS.withTargetLayout(
                      MemoryLayout.sequenceLayout(
                          LAST_ERROR_CAPACITY_BYTES, ValueLayout.JAVA_BYTE)),
                  ValueLayout.ADDRESS));
      final MethodHandle loadMjcfWithRobotHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_load_mjcf_with_robot_v2"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.ADDRESS,
                  ValueLayout.ADDRESS));
      final MethodHandle modelInfoHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_model_info"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT, ValueLayout.ADDRESS, ValueLayout.ADDRESS));
      final MethodHandle objectNameHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_object_name"),
              FunctionDescriptor.of(
                  ValueLayout.ADDRESS.withTargetLayout(
                      MemoryLayout.sequenceLayout(Long.MAX_VALUE, ValueLayout.JAVA_BYTE)),
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.JAVA_INT));
      final MethodHandle actuatorInfoHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_actuator_info"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS));
      final MethodHandle massPropertiesHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_mass_properties"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS));
      final MethodHandle findOverlapHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_find_overlap"),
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
                  ValueLayout.ADDRESS));
      final MethodHandle readJointStatesHandle =
          linker.downcallHandle(
              lookup.findOrThrow("yaps_world_read_joint_states"),
              FunctionDescriptor.of(
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS,
                  ValueLayout.ADDRESS,
                  ValueLayout.JAVA_INT,
                  ValueLayout.ADDRESS));
      return new NativePhysicsBridge(
          arena,
          loadMjcfHandle,
          loadMjcfWithRobotHandle,
          modelInfoHandle,
          objectNameHandle,
          actuatorInfoHandle,
          massPropertiesHandle,
          findOverlapHandle,
          readJointStatesHandle,
          destroyHandle,
          stepHandle,
          setBodyWrenchHandle,
          setBodyPoseHandle,
          setBodyVelocityHandle,
          readBodyStatesHandle,
          raycastBatchHandle,
          setBallLiftHandle,
          readFluidCoefficientsHandle,
          lastErrorHandle,
          worldHandle,
          mujocoEnabled,
          config);
    } catch (final Throwable t) {
      // The world is not in the arena, so closing the arena does not free it.
      if (destroyOnFailure != null) {
        try {
          destroyOnFailure.invokeExact(createdWorld);
        } catch (final Throwable suppressed) {
          t.addSuppressed(suppressed);
        }
      }
      arena.close();
      if (t instanceof RuntimeException runtimeException) {
        throw runtimeException;
      }
      throw new IllegalStateException("Failed to initialize YAPS native physics bridge", t);
    }
  }

  /** Returns the version of the library, or 0 for one from before there was a version. */
  @SuppressWarnings("restricted")
  static int readAbiVersion(final SymbolLookup lookup, final Linker linker) throws Throwable {
    final Optional<MemorySegment> function = lookup.find("yaps_abi_version");
    if (function.isEmpty()) {
      return 0;
    }
    final MethodHandle handle =
        linker.downcallHandle(function.get(), FunctionDescriptor.of(ValueLayout.JAVA_INT));
    return (int) handle.invokeExact();
  }

  static void requireAbiVersion(final Path libraryPath, final int found) {
    if (found != ABI_VERSION) {
      throw new IllegalStateException(
          "The native library "
              + libraryPath
              + " belongs to another version of YAPS (interface "
              + (found == 0 ? "from before 2" : found)
              + ", but this version needs "
              + ABI_VERSION
              + "). Use the JAR and the native library of the same YAPS version.");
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
   * <p>A successful load also recovers a world whose solver diverged. After a failed load the
   * previous scene, if any, stays in place.
   *
   * @param mjcfXml non-blank MJCF XML string
   * @throws IllegalArgumentException if {@code mjcfXml} is blank
   * @throws IllegalStateException if parsing or compilation fails, with the MuJoCo error text in
   *     the message, or if the bridge is closed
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
        throw new IllegalStateException(
            "yaps_world_load_mjcf failed with status code " + status + nativeErrorDetail());
      }
      onModelLoaded();
      if (bodyNames.size() <= maxBodies) {
        // Makes the bodies readable before the first step.
        refreshBodyStates();
        lastBodyCount = bodyNames.size();
      }
    } catch (final Throwable t) {
      if (t instanceof RuntimeException runtimeException) {
        throw runtimeException;
      }
      throw new IllegalStateException("Unexpected error invoking yaps_world_load_mjcf", t);
    }
  }

  /**
   * Loads an arena and places a robot from its own MJCF document in it.
   *
   * <p>The body and actuator buffers grow if the robot needs more room than the world configuration
   * asked for. Success and failure otherwise behave as for {@link #loadMjcf(String)}.
   *
   * @param arenaXml MJCF XML string of the arena, without the robot
   * @param robot robot to add
   * @param placement start position, wheel positions and name prefix
   * @throws IllegalStateException if parsing, attaching or compilation fails, with the MuJoCo error
   *     text in the message, or if the bridge is closed
   */
  public void loadMjcfWithRobot(
      final String arenaXml, final RobotModel robot, final RobotPlacement placement) {
    ensureOpen();
    Objects.requireNonNull(arenaXml, "arenaXml");
    Objects.requireNonNull(robot, "robot");
    Objects.requireNonNull(placement, "placement");
    try (Arena callArena = Arena.ofConfined()) {
      final Path assets = robot.assetDirectory();
      final MemorySegment segment = callArena.allocate(ROBOT_PLACEMENT_LAYOUT);
      segment.set(ValueLayout.ADDRESS, 0L, callArena.allocateFrom(robot.mjcfXml()));
      segment.set(
          ValueLayout.ADDRESS,
          8L,
          assets == null
              ? MemorySegment.NULL
              : callArena.allocateFrom(assets.toAbsolutePath().toString()));
      segment.set(ValueLayout.ADDRESS, 16L, callArena.allocateFrom(robot.rootBodyName()));
      segment.set(ValueLayout.ADDRESS, 24L, callArena.allocateFrom(placement.namePrefix()));
      segment.set(ValueLayout.JAVA_DOUBLE, 32L, placement.xMeters());
      segment.set(ValueLayout.JAVA_DOUBLE, 40L, placement.yMeters());
      segment.set(ValueLayout.JAVA_DOUBLE, 48L, placement.zMeters());
      segment.set(ValueLayout.JAVA_DOUBLE, 56L, placement.wheelOffsetXMeters());
      segment.set(ValueLayout.JAVA_DOUBLE, 64L, placement.wheelOffsetYMeters());
      segment.set(
          ValueLayout.JAVA_DOUBLE, 72L, placement.wheelRadiusMeters() - robot.originHeightMeters());
      segment.set(ValueLayout.JAVA_DOUBLE, 80L, placement.wheelRadiusMeters());
      segment.set(ValueLayout.JAVA_DOUBLE, 88L, placement.middleWheelDropMeters());
      final int status =
          (int)
              loadMjcfWithRobotHandle.invokeExact(
                  worldHandle, callArena.allocateFrom(arenaXml), segment);
      if (status != STATUS_OK) {
        throw new IllegalStateException(
            "yaps_world_load_mjcf_with_robot_v2 failed with status code "
                + status
                + nativeErrorDetail());
      }
      onModelLoaded();
      growBuffers(bodyNames.size(), actuatorNames.size());
      // Makes the bodies readable before the first step.
      refreshBodyStates();
      lastBodyCount = bodyNames.size();
    } catch (final Throwable t) {
      if (t instanceof RuntimeException runtimeException) {
        throw runtimeException;
      }
      throw new IllegalStateException(
          "Unexpected error invoking yaps_world_load_mjcf_with_robot_v2", t);
    }
  }

  /**
   * Returns the MJCF names of all dynamic bodies. The position in the list is the body index that
   * {@link #readBodySnapshot(int)} and the body setters take. Unnamed bodies are empty strings.
   *
   * @return immutable list of body names, empty if no scene is loaded
   */
  public List<String> bodyNames() {
    return bodyNames;
  }

  /**
   * Returns the MJCF names of all slide and hinge joints. The position in the list is the index
   * that {@link #jointPosition(int)} and {@link #jointVelocity(int)} take.
   *
   * @return immutable list of joint names, empty if no scene is loaded
   */
  public List<String> jointNames() {
    return jointNames;
  }

  /**
   * Returns the MJCF names of all actuators. The position in the list is the actuator ID that
   * {@link #queueActuatorCommand} takes.
   *
   * @return immutable list of actuator names, empty if no scene is loaded
   */
  public List<String> actuatorNames() {
    return actuatorNames;
  }

  /**
   * Reads what an actuator does with its command. Meant for checks after a load, not for a loop.
   *
   * @param index index in {@link #actuatorNames()}
   * @return joint, type and gear of the actuator
   */
  public ActuatorProperties actuatorProperties(final int index) {
    Objects.checkIndex(index, actuatorNames.size());
    try (Arena callArena = Arena.ofConfined()) {
      final MemorySegment info = callArena.allocate(ACTUATOR_INFO_LAYOUT);
      requireOk(
          (int) actuatorInfoHandle.invokeExact(worldHandle, index, info),
          "yaps_world_actuator_info");
      // An id that is out of range, as for an actuator without a joint, has an empty name.
      return new ActuatorProperties(
          readName(OBJECT_JOINT, info.get(ValueLayout.JAVA_INT, 0L)),
          info.get(ValueLayout.JAVA_INT, 4L) != 0,
          info.get(ValueLayout.JAVA_DOUBLE, 8L));
    } catch (final RuntimeException | Error e) {
      throw e;
    } catch (final Throwable t) {
      throw new IllegalStateException("yaps_world_actuator_info failed", t);
    }
  }

  /**
   * Returns the position of a slide or hinge joint after the most recent load or step.
   *
   * @param index index in {@link #jointNames()}
   * @return position in meters or radians
   */
  public double jointPosition(final int index) {
    ensureOpen();
    return jointStateBuffer.get(ValueLayout.JAVA_DOUBLE, jointOffset(index) + 8L);
  }

  /**
   * Returns the velocity of a slide or hinge joint after the most recent load or step.
   *
   * @param index index in {@link #jointNames()}
   * @return velocity in m/s or rad/s
   */
  public double jointVelocity(final int index) {
    ensureOpen();
    return jointStateBuffer.get(ValueLayout.JAVA_DOUBLE, jointOffset(index) + 16L);
  }

  /**
   * Returns the mass and center of mass of a body and everything attached to it.
   *
   * @param bodyIndex zero-based dynamic body index
   * @return mass properties at the current joint positions
   */
  public BodyMassProperties massProperties(final int bodyIndex) {
    ensureOpen();
    try (Arena callArena = Arena.ofConfined()) {
      final MemorySegment out = callArena.allocate(ValueLayout.JAVA_DOUBLE, 7L);
      final int status = (int) massPropertiesHandle.invokeExact(worldHandle, bodyIndex, out);
      if (status != STATUS_OK) {
        throw new IllegalArgumentException("No body with index " + bodyIndex);
      }
      final double[] v = out.toArray(ValueLayout.JAVA_DOUBLE);
      return new BodyMassProperties(v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
    } catch (final Throwable t) {
      if (t instanceof RuntimeException runtimeException) {
        throw runtimeException;
      }
      throw new IllegalStateException("Unexpected error invoking yaps_world_mass_properties", t);
    }
  }

  /**
   * Queues an actuator command in the pre-allocated off-heap command buffer for the next step.
   *
   * <p>The native kernel copies {@code commandValue} unchanged to MuJoCo {@code
   * data->ctrl[actuatorId]}. The actuator element in the MJCF (motor, position, velocity and so on)
   * decides what the value means; {@code controlMode} is informational and is never rejected.
   *
   * @param actuatorId stable actuator identifier
   * @param controlMode actuator control mode code
   * @param commandValue finite setpoint in the units expected by the MJCF actuator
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
   * Returns the solver iterations used by the last substep of the most recent step, as the maximum
   * over all constraint islands.
   *
   * @return solver iteration count
   */
  public int solverIterationsUsed() {
    return lastSolverIterationsUsed;
  }

  /**
   * Returns how often MuJoCo ran out of contact buffer space since the MJCF was loaded. Any value
   * above zero means contacts were dropped, which can look like bodies passing through each other.
   *
   * @return cumulative {@code mjWARN_CONTACTFULL} count
   */
  public int contactBufferFullWarnings() {
    return contactBufferFullWarnings;
  }

  /**
   * Returns how often MuJoCo ran out of constraint buffer space since the MJCF was loaded. Any
   * value above zero means constraints were dropped.
   *
   * @return cumulative {@code mjWARN_CNSTRFULL} count
   */
  public int constraintBufferFullWarnings() {
    return constraintBufferFullWarnings;
  }

  /**
   * Reads an immutable 6-DoF rigid-body snapshot from the off-heap state buffer.
   *
   * <p>If {@link #setBodyPose} or {@link #setBodyVelocity} ran since the last step, body states are
   * first recomputed so the snapshot reflects the change. Contact flags still describe the last
   * step.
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
    if (bodyStatesStale) {
      refreshBodyStates();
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

  /**
   * Copies the kinematic state of one body into a caller-owned array, without heap allocation.
   *
   * <p>The order is position XYZ, quaternion WXYZ, linear velocity XYZ, angular velocity XYZ, with
   * the same units, frames and refresh rule as {@link #readBodySnapshot}.
   *
   * @param index zero-based snapshot index in {@code [0, bodyCount())}
   * @param outState array of at least {@link #BODY_STATE_VALUES} elements, overwritten in place
   * @throws IndexOutOfBoundsException if {@code index} is out of range
   */
  public void copyBodyState(final int index, final double[] outState) {
    ensureOpen();
    Objects.requireNonNull(outState, "outState");
    if (outState.length < BODY_STATE_VALUES) {
      throw new IllegalArgumentException("outState must have length >= " + BODY_STATE_VALUES);
    }
    if (index < 0 || index >= lastBodyCount) {
      throw new IndexOutOfBoundsException(
          "Body snapshot index " + index + " out of bounds for count " + lastBodyCount);
    }
    if (bodyStatesStale) {
      refreshBodyStates();
    }
    // The doubles follow the two leading 32-bit fields without padding.
    final long firstDouble = index * BODY_STATE_STRIDE + 2L * Integer.BYTES;
    for (int k = 0; k < BODY_STATE_VALUES; k++) {
      outState[k] =
          bodyStateBuffer.get(ValueLayout.JAVA_DOUBLE, firstDouble + k * (long) Double.BYTES);
    }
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
   * <p>When velocity is kept, linear velocity stays the same in the world frame, while spin stays
   * the same relative to the body and so turns with the new orientation. Call {@link
   * #setBodyVelocity} afterwards to set a specific world-frame spin.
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
      bodyStatesStale = true;
    } catch (Throwable ex) {
      throw new IllegalStateException("Failed to invoke yaps_world_set_body_pose", ex);
    }
  }

  /**
   * Finds the part of the field that a robot would be deepest inside at a pose. Nothing moves.
   *
   * <p>The carpet and loose objects, such as game pieces, do not count.
   *
   * @param bodyIndex zero-based index of the robot's root body, which needs a free joint
   * @param posXMeters world X position in meters
   * @param posYMeters world Y position in meters
   * @param posZMeters world Z position in meters
   * @param quatW quaternion W component
   * @param quatX quaternion X component
   * @param quatY quaternion Y component
   * @param quatZ quaternion Z component
   * @return the deepest overlap, or empty if the robot touches no part of the field
   */
  public Optional<GeomOverlap> findOverlap(
      final int bodyIndex,
      final double posXMeters,
      final double posYMeters,
      final double posZMeters,
      final double quatW,
      final double quatX,
      final double quatY,
      final double quatZ) {
    ensureOpen();
    try (Arena callArena = Arena.ofConfined()) {
      // Two 32-bit indices and a double.
      final MemorySegment out = callArena.allocate(16L, 8L);
      final int status =
          (int)
              findOverlapHandle.invokeExact(
                  worldHandle,
                  bodyIndex,
                  posXMeters,
                  posYMeters,
                  posZMeters,
                  quatW,
                  quatX,
                  quatY,
                  quatZ,
                  out);
      requireOk(status, "yaps_world_find_overlap");
      final int geom = out.get(ValueLayout.JAVA_INT, 0L);
      final int body = out.get(ValueLayout.JAVA_INT, 4L);
      return geom < 0
          ? Optional.empty()
          : Optional.of(
              new GeomOverlap(
                  readName(OBJECT_GEOM, geom),
                  body < 0 ? "" : readName(OBJECT_BODY, body),
                  out.get(ValueLayout.JAVA_DOUBLE, 8L)));
    } catch (final Throwable t) {
      if (t instanceof RuntimeException runtimeException) {
        throw runtimeException;
      }
      throw new IllegalStateException("Unexpected error invoking yaps_world_find_overlap", t);
    }
  }

  /**
   * Creates a batch of rays for {@link #castRays}. Its memory is freed when this bridge closes, so
   * create it once and not in every loop.
   *
   * @param rayCount number of rays, at least 1
   * @return new batch whose rays still have to be placed
   */
  public RaycastBatch createRaycastBatch(final int rayCount) {
    ensureOpen();
    return new RaycastBatch(arena, rayCount);
  }

  /**
   * Casts all rays of a batch with one native call and without heap allocation. Nothing moves.
   *
   * <p>The rays see poses set with {@link #setBodyPose} since the last step. Without a loaded
   * scene, or without MuJoCo, every ray misses.
   *
   * @param batch rays to cast, which also receives the results
   * @throws IllegalArgumentException if a ray was not placed, has a value that is not finite or not
   *     in range, or excludes a body that does not exist. The batch then keeps its earlier results.
   * @throws IllegalStateException if the bridge is closed or the solver diverged
   */
  public void castRays(final RaycastBatch batch) {
    ensureOpen();
    Objects.requireNonNull(batch, "batch");
    final int status;
    try {
      status =
          (int)
              raycastBatchHandle.invokeExact(
                  worldHandle, batch.requestSegment(), batch.rayCount(), batch.hitSegment());
    } catch (final Throwable t) {
      throw new IllegalStateException("Unexpected error invoking yaps_raycast_batch", t);
    }
    if (status == STATUS_INVALID_ARGUMENT || status == STATUS_NON_FINITE_INPUT) {
      throw new IllegalArgumentException(
          "yaps_raycast_batch rejected its input (status " + status + ")" + nativeErrorDetail());
    }
    requireOk(status, "yaps_raycast_batch");
  }

  /**
   * Returns the MJCF name of a geom, such as one from {@link RaycastBatch#hitGeomId}. This creates
   * a new string, so do not call it in a control loop.
   *
   * @param geomId MuJoCo geom id
   * @return name, or an empty string if the geom has none or does not exist
   */
  public String geomName(final int geomId) {
    ensureOpen();
    try {
      return readName(OBJECT_GEOM, geomId);
    } catch (final Throwable t) {
      throw new IllegalStateException("Unexpected error invoking yaps_world_object_name", t);
    }
  }

  /**
   * Advances the native world by {@code stepSeconds} and refreshes the body snapshots.
   *
   * @param stepSeconds positive duration in seconds, at most 10
   * @throws IllegalArgumentException if the duration is out of range or a queued command is not
   *     finite
   * @throws IllegalStateException if the bridge is closed, if the scene has more dynamic bodies
   *     than {@link PhysicsKernelConfig#maxBodies()}, or if the solver diverged. After a divergence
   *     every step fails until {@link #loadMjcf(String)} succeeds.
   */
  @Override
  public void step(final double stepSeconds) {
    ensureOpen();
    if (!Double.isFinite(stepSeconds) || stepSeconds <= 0.0 || stepSeconds > MAX_STEP_SECONDS) {
      throw new IllegalArgumentException(
          "stepSeconds must be positive and at most "
              + MAX_STEP_SECONDS
              + ", but was "
              + stepSeconds);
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
                  jointStateBuffer,
                  maxJoints,
                  stepStatsSegment);
    } catch (final Throwable t) {
      throw new IllegalStateException("Unexpected error invoking yaps_world_step", t);
    }

    if (status == STATUS_NON_FINITE_INPUT) {
      throw new IllegalArgumentException(
          "Native physics kernel rejected non-finite input (status " + status + ")");
    }
    if (status == STATUS_SOLVER_DIVERGED) {
      // The buffer still holds the last good step, which must not be mistaken for current state.
      lastBodyCount = 0;
      lastActiveContactCount = 0;
      diverged = true;
      throw new IllegalStateException(
          "Native physics solver diverged (status " + status + ")" + nativeErrorDetail());
    }
    if (status == STATUS_CAPACITY_EXCEEDED) {
      throw new IllegalStateException(
          "Native physics capacity exceeded (status " + status + ")" + nativeErrorDetail());
    }
    if (status != STATUS_OK) {
      throw new IllegalStateException(
          "yaps_world_step failed with status code " + status + nativeErrorDetail());
    }

    lastBodyCount = bodyCountSegment.get(ValueLayout.JAVA_INT, 0L);
    totalSubstepsExecuted = stepStatsSegment.get(ValueLayout.JAVA_LONG, 0L);
    simulatedTimeSeconds = stepStatsSegment.get(ValueLayout.JAVA_DOUBLE, 8L);
    lastActiveContactCount = stepStatsSegment.get(ValueLayout.JAVA_INT, 16L);
    lastSolverIterationsUsed = stepStatsSegment.get(ValueLayout.JAVA_INT, 20L);
    contactBufferFullWarnings = stepStatsSegment.get(ValueLayout.JAVA_INT, 24L);
    constraintBufferFullWarnings = stepStatsSegment.get(ValueLayout.JAVA_INT, 28L);
    bodyStatesStale = false;
  }

  @Override
  public long totalSubstepsExecuted() {
    return totalSubstepsExecuted;
  }

  /**
   * Frees the native world, the library and all buffers.
   *
   * @throws WrongThreadException if another thread opened the bridge. It then stays open, so that
   *     its own thread can still close it.
   */
  @Override
  public void close() {
    if (closed) {
      return;
    }
    if (!bodyCountSegment.isAccessibleBy(Thread.currentThread())) {
      throw new WrongThreadException("NativePhysicsBridge.close() needs the thread that opened it");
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

  private long jointOffset(final int index) {
    if (diverged) {
      throw new IllegalStateException("No joint states, because the native solver diverged");
    }
    return Objects.checkIndex(index, jointNames.size()) * JOINT_STATE_STRIDE;
  }

  /** Resets the step results, and reads the names and initial joint states of the new model. */
  private void onModelLoaded() throws Throwable {
    clearStepResults();
    pendingCommandCount = 0;
    totalSubstepsExecuted = 0;
    simulatedTimeSeconds = 0.0;
    try (Arena callArena = Arena.ofConfined()) {
      final MemorySegment info = callArena.allocate(MODEL_INFO_LAYOUT);
      requireOk((int) modelInfoHandle.invokeExact(worldHandle, info), "yaps_world_model_info");
      bodyNames = readNames(OBJECT_BODY, info.get(ValueLayout.JAVA_INT, 0L));
      actuatorNames = readNames(OBJECT_ACTUATOR, info.get(ValueLayout.JAVA_INT, 12L));

      final int jointCount = info.get(ValueLayout.JAVA_INT, 8L);
      if (jointCount > maxJoints) {
        jointStateBuffer = arena.allocate(JOINT_STATE_LAYOUT, jointCount);
        maxJoints = jointCount;
      }
      final MemorySegment written = callArena.allocate(ValueLayout.JAVA_INT);
      requireOk(
          (int)
              readJointStatesHandle.invokeExact(worldHandle, jointStateBuffer, maxJoints, written),
          "yaps_world_read_joint_states");
      final List<String> names = new ArrayList<>(jointCount);
      for (int i = 0; i < jointCount; i++) {
        final int id = jointStateBuffer.get(ValueLayout.JAVA_INT, i * JOINT_STATE_STRIDE);
        names.add(readName(OBJECT_JOINT, id));
      }
      jointNames = List.copyOf(names);
    }
  }

  private void growBuffers(final int bodies, final int actuators) {
    if (bodies > maxBodies) {
      bodyStateBuffer = arena.allocate(BODY_STATE_LAYOUT, bodies);
      maxBodies = bodies;
    }
    if (actuators > maxActuators) {
      commandBuffer = arena.allocate(ACTUATOR_COMMAND_LAYOUT, actuators);
      maxActuators = actuators;
    }
  }

  private List<String> readNames(final int kind, final int count) throws Throwable {
    final List<String> names = new ArrayList<>(count);
    for (int i = 0; i < count; i++) {
      names.add(readName(kind, i));
    }
    return List.copyOf(names);
  }

  private String readName(final int kind, final int id) throws Throwable {
    return ((MemorySegment) objectNameHandle.invokeExact(worldHandle, kind, id)).getString(0L);
  }

  private void requireOk(final int status, final String function) {
    if (status != STATUS_OK) {
      throw new IllegalStateException(
          function + " failed with status code " + status + nativeErrorDetail());
    }
  }

  private void clearStepResults() {
    lastBodyCount = 0;
    lastActiveContactCount = 0;
    lastSolverIterationsUsed = 0;
    contactBufferFullWarnings = 0;
    constraintBufferFullWarnings = 0;
    bodyStatesStale = false;
    diverged = false;
  }

  private void refreshBodyStates() {
    final int status;
    try {
      status =
          (int)
              readBodyStatesHandle.invokeExact(
                  worldHandle, bodyStateBuffer, maxBodies, bodyCountSegment);
    } catch (final Throwable t) {
      throw new IllegalStateException("Unexpected error invoking yaps_world_read_body_states", t);
    }
    if (status != STATUS_OK) {
      throw new IllegalStateException(
          "yaps_world_read_body_states failed with status code " + status + nativeErrorDetail());
    }
    bodyStatesStale = false;
  }

  /** Returns the native error text prefixed with {@code ": "}, or an empty string if none. */
  private String nativeErrorDetail() {
    final String detail;
    try {
      detail = ((MemorySegment) lastErrorHandle.invokeExact(worldHandle)).getString(0L);
    } catch (final Throwable t) {
      throw new IllegalStateException("Unexpected error invoking yaps_world_last_error", t);
    }
    return detail.isEmpty() ? "" : ": " + detail;
  }

  private void ensureOpen() {
    if (closed) {
      throw new IllegalStateException("NativePhysicsBridge has been closed");
    }
  }

  /**
   * Gives a ball a Magnus lift that levels off at high spin, until the next MJCF is loaded. It
   * replaces the lift of MuJoCo, which grows with the spin without a limit.
   *
   * <p>The lift coefficient is {@code maxLiftCoefficient * (1 - exp(-liftSlope * S))} with {@code S
   * = radius * spin / airspeed}. Drag and spin decay stay as the MJCF sets them. The air that moves
   * with the ball adds to its inertia.
   *
   * @param bodyIndex zero-based dynamic body index of a free body with one centered sphere
   * @param maxLiftCoefficient lift coefficient at endless spin, zero or more
   * @param liftSlope how fast the lift levels off, above zero
   * @throws IllegalStateException if the body is not such a ball, the MJCF has no air density or it
   *     selects the RK4 integrator
   */
  public void setBallLift(
      final int bodyIndex, final double maxLiftCoefficient, final double liftSlope) {
    ensureOpen();
    final int status;
    try {
      status =
          (int)
              setBallLiftHandle.invokeExact(worldHandle, bodyIndex, maxLiftCoefficient, liftSlope);
    } catch (final Throwable t) {
      throw new IllegalStateException("Unexpected error invoking yaps_world_set_ball_lift", t);
    }
    requireOk(status, "yaps_world_set_ball_lift");
  }

  /**
   * Returns the fluid coefficients that MuJoCo uses for the first geom of a body, its {@code
   * mjModel.geom_fluid}. This creates an array, so do not call it in a control loop.
   *
   * @param bodyIndex zero-based dynamic body index
   * @return twelve values: the switch of the ellipsoid model, blunt drag, slender drag, angular
   *     drag, Kutta lift, Magnus lift, three added masses and three added inertias
   * @throws IllegalStateException if there is no such body, or it has no geom
   */
  public double[] fluidCoefficients(final int bodyIndex) {
    ensureOpen();
    try (Arena callArena = Arena.ofConfined()) {
      final MemorySegment out = callArena.allocate(ValueLayout.JAVA_DOUBLE, FLUID_VALUES);
      final int status;
      try {
        status = (int) readFluidCoefficientsHandle.invokeExact(worldHandle, bodyIndex, out);
      } catch (final Throwable t) {
        throw new IllegalStateException(
            "Unexpected error invoking yaps_world_read_fluid_coefficients", t);
      }
      requireOk(status, "yaps_world_read_fluid_coefficients");
      return out.toArray(ValueLayout.JAVA_DOUBLE);
    }
  }

  /**
   * Sets the world-frame linear and angular velocity of a free-joint rigid body.
   *
   * <p>The linear velocity applies to the body frame origin. The native kernel rotates the angular
   * velocity into the body's current orientation, so set the pose first when changing both.
   *
   * @param bodyIndex zero-based dynamic body index
   * @param vx world-frame linear velocity along +X in m/s
   * @param vy world-frame linear velocity along +Y in m/s
   * @param vz world-frame linear velocity along +Z in m/s
   * @param wx world-frame angular velocity about +X in rad/s
   * @param wy world-frame angular velocity about +Y in rad/s
   * @param wz world-frame angular velocity about +Z in rad/s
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
      bodyStatesStale = true;
    } catch (Throwable ex) {
      throw new IllegalStateException("Failed to invoke yaps_world_set_body_velocity", ex);
    }
  }
}
