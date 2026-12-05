// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

/**
 * @file yaps_physics_abi.h
 * @brief Flat C99 Foreign Function & Memory (FFM) ABI for YAPS (Yet Another Physics Simulator).
 *
 * All quantities use strict SI units (meters, kilograms, seconds, radians, newtons, newton-meters)
 * in the WPILib 2027 Center/Red right-handed North-West-Up (NWU) coordinate frame:
 *   +X: away from the Red Alliance wall
 *   +Y: left when facing +X
 *   +Z: vertically upward (gravity defaults to -9.80665 m/s^2 along Z)
 *
 * Design invariants:
 *   1. All structs use explicit fixed-width types and natural 8-byte alignment for zero-copy
 *      Java 25 MemorySegment access.
 *   2. yaps_world_step() performs zero dynamic heap allocations and NEVER invokes Java upcalls.
 *   3. All floating-point inputs are validated fail-closed (NaN / Inf rejected).
 */

#ifndef YAPS_PHYSICS_ABI_H
#define YAPS_PHYSICS_ABI_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
  #if defined(YAPS_NATIVE_BUILD_SHARED)
    #define YAPS_API __declspec(dllexport)
  #else
    #define YAPS_API __declspec(dllimport)
  #endif
#else
  #define YAPS_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** Opaque handle representing an isolated deterministic physics world instance. */
typedef struct YapsWorld YapsWorld;

/** Status codes returned by all YAPS native ABI entry points. */
typedef enum YapsStatusCode {
  YAPS_STATUS_OK = 0,
  YAPS_STATUS_INVALID_ARGUMENT = 1,
  YAPS_STATUS_NON_FINITE_INPUT = 2,
  YAPS_STATUS_OUT_OF_MEMORY = 3,
  YAPS_STATUS_BACKEND_FAILURE = 4,
  YAPS_STATUS_CAPACITY_EXCEEDED = 5
} YapsStatusCode;

/** Immutable world initialization parameters. */
typedef struct YapsWorldConfig {
  double gravity_z_meters_per_sec_sq; /**< Vertical gravity acceleration (default -9.80665). */
  double substep_seconds;             /**< Fixed internal substep duration (default 0.001 s = 1 kHz). */
  uint64_t deterministic_seed;        /**< Master PRNG seed for deterministic noise and jitter. */
  uint32_t max_bodies;                /**< Pre-allocated rigid/articulated body capacity. */
  uint32_t max_actuators;             /**< Pre-allocated actuator command slot capacity. */
} YapsWorldConfig;

/** Per-actuator command written by Java into the off-heap command buffer before each step. */
typedef struct YapsActuatorCommand {
  uint32_t actuator_id;        /**< Stable actuator index assigned at robot assembly creation. */
  uint32_t control_mode;       /**< 0 = voltage/duty, 1 = torque-current, 2 = velocity, 3 = position. */
  double command_value;        /**< Mode-specific setpoint in SI units (V, N*m, rad/s, or rad). */
  double bus_voltage_volts;    /**< Local ESC supply voltage after battery sag and wire drop. */
} YapsActuatorCommand;

/** Per-body 6-DoF kinematic snapshot written by the native kernel after each step. */
typedef struct YapsBodyState {
  uint32_t body_id;            /**< Stable body index (1-based MuJoCo dynamic body index). */
  uint32_t contact_flags;      /**< Bitmask of active contact surfaces. */
  double position_x_meters;
  double position_y_meters;
  double position_z_meters;
  double quaternion_w;
  double quaternion_x;
  double quaternion_y;
  double quaternion_z;
  double linear_velocity_x_mps;
  double linear_velocity_y_mps;
  double linear_velocity_z_mps;
  double angular_velocity_x_rps;
  double angular_velocity_y_rps;
  double angular_velocity_z_rps;
} YapsBodyState;

/** Diagnostic telemetry written alongside the state snapshot after each batched step. */
typedef struct YapsStepStats {
  uint64_t total_substeps_executed;
  double simulated_time_seconds;
  uint32_t active_contact_count;
  uint32_t solver_iterations_used;
} YapsStepStats;

/**
 * Returns 1 if this native library was compiled and linked with the MuJoCo physics kernel, or 0
 * if built in standalone ABI-stub mode.
 */
YAPS_API int32_t yaps_backend_is_mujoco_enabled(void);

/**
 * Creates a new isolated physics world.
 *
 * @param config    Non-null world configuration; all doubles must be finite and positive where required.
 * @param out_world Output pointer receiving the newly allocated world handle.
 * @return YAPS_STATUS_OK on success, or an error status code.
 */
YAPS_API YapsStatusCode yaps_world_create(const YapsWorldConfig* config, YapsWorld** out_world);

/**
 * Loads an MJCF XML scene description into an existing physics world, compiling the MuJoCo model
 * and applying the world's configured gravity and fixed substep duration.
 *
 * @param world    Valid world handle.
 * @param mjcf_xml Null-terminated UTF-8 MJCF XML string.
 * @return YAPS_STATUS_OK on success, or an error status code.
 */
YAPS_API YapsStatusCode yaps_world_load_mjcf(YapsWorld* world, const char* mjcf_xml);

/**
 * Destroys a physics world and releases all associated native memory. Safe to call with NULL.
 */
YAPS_API void yaps_world_destroy(YapsWorld* world);

/**
 * Applies an external spatial wrench (world-frame force in N and torque in N*m) to a dynamic
 * body before the next step. Pass zeros to clear applied external forces.
 *
 * @param world       Valid world handle.
 * @param body_index  0-based dynamic body index (mapped to MuJoCo body_id = body_index + 1).
 * @param force_x_n   World-frame force along +X in newtons.
 * @param force_y_n   World-frame force along +Y in newtons.
 * @param force_z_n   World-frame force along +Z in newtons.
 * @param torque_x_nm World-frame torque about +X in newton-meters.
 * @param torque_y_nm World-frame torque about +Y in newton-meters.
 * @param torque_z_nm World-frame torque about +Z in newton-meters.
 * @return YAPS_STATUS_OK on success, or an error status code.
 */
YAPS_API YapsStatusCode yaps_world_set_body_wrench(
    YapsWorld* world,
    uint32_t body_index,
    double force_x_n,
    double force_y_n,
    double force_z_n,
    double torque_x_nm,
    double torque_y_nm,
    double torque_z_nm);

/** Teleports a free-joint rigid body to a world-frame pose and optionally zeroes its velocity. */
YAPS_API YapsStatusCode yaps_world_set_body_pose(
    YapsWorld* world,
    uint32_t body_index,
    double pos_x_m,
    double pos_y_m,
    double pos_z_m,
    double quat_w,
    double quat_x,
    double quat_y,
    double quat_z,
    uint8_t zero_velocity);

/**
 * Advances the physics world synchronously by step_seconds using fixed internal substeps.
 *
 * IMPORTANT FOR JAVA 25 FFM: Do NOT bind this function with Linker.Option.critical().
 */
/** Sets world-frame linear and body-frame angular velocity of a free-joint rigid body. */
YAPS_API YapsStatusCode yaps_world_set_body_velocity(
    YapsWorld* world, uint32_t body_index,
    double vx_mps, double vy_mps, double vz_mps,
    double wx_rps, double wy_rps, double wz_rps);

YAPS_API YapsStatusCode yaps_world_step(
    YapsWorld* world,
    double step_seconds,
    const YapsActuatorCommand* commands,
    uint32_t command_count,
    YapsBodyState* out_body_states,
    uint32_t body_capacity,
    uint32_t* out_body_count,
    YapsStepStats* out_stats);

#ifdef __cplusplus
}
#endif

#endif /* YAPS_PHYSICS_ABI_H */
