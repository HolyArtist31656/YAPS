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
 *   4. Body velocities are world-frame in both directions. Linear velocity is that of the body
 *      frame origin (the reported position), not of the center of mass. Angular velocity is
 *      expressed in world axes, so a value read from YapsBodyState can be written back unchanged.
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

/** Largest accepted YapsWorldConfig.worker_threads value. */
#define YAPS_MAX_WORKER_THREADS 64U

/** Size in bytes, including the terminator, of the buffer behind yaps_world_last_error(). */
#define YAPS_LAST_ERROR_CAPACITY 1024U

/** YapsRaycastRequest.flags: bit n lets the ray hit the geoms of MJCF geom group n (0 to 5). */
#define YAPS_RAYCAST_GROUPS_MASK 0x3FU

/** YapsRaycastRequest.flags: lets the ray hit geoms that cannot move, such as walls and carpet. */
#define YAPS_RAYCAST_HIT_STATIC 0x80000000U

/** Opaque handle representing an isolated deterministic physics world instance. */
typedef struct YapsWorld YapsWorld;

/** Status codes returned by all YAPS native ABI entry points. */
typedef enum YapsStatusCode {
  YAPS_STATUS_OK = 0,
  YAPS_STATUS_INVALID_ARGUMENT = 1,
  YAPS_STATUS_NON_FINITE_INPUT = 2,
  YAPS_STATUS_OUT_OF_MEMORY = 3,
  YAPS_STATUS_BACKEND_FAILURE = 4,
  YAPS_STATUS_CAPACITY_EXCEEDED = 5,
  /** The solver hit a NaN, Inf or huge state. The world stays unusable until MJCF is reloaded. */
  YAPS_STATUS_SOLVER_DIVERGED = 6
} YapsStatusCode;

/** Immutable world initialization parameters (40 bytes). */
typedef struct YapsWorldConfig {
  double gravity_z_meters_per_sec_sq; /**< Vertical gravity acceleration (default -9.80665). */
  double substep_seconds;             /**< Fixed internal substep duration (default 0.001 s = 1 kHz). */
  uint64_t deterministic_seed;        /**< Master PRNG seed for deterministic noise and jitter. */
  uint32_t max_bodies;                /**< Pre-allocated rigid/articulated body capacity. */
  uint32_t max_actuators;             /**< Pre-allocated actuator command slot capacity. */
  uint32_t worker_threads;            /**< 0 = automatic, 1 = single-threaded, 2 or more = size of
                                           the MuJoCo worker pool (max YAPS_MAX_WORKER_THREADS). */
  uint32_t reserved;                  /**< Explicit padding to an 8-byte boundary; set to 0. */
} YapsWorldConfig;

/** Per-actuator command written by Java into the off-heap command buffer before each step. */
typedef struct YapsActuatorCommand {
  uint32_t actuator_id;        /**< Stable actuator index assigned at robot assembly creation. */
  uint32_t control_mode;       /**< 0 = voltage/duty, 1 = torque-current, 2 = velocity,
                                    3 = position. Informational: never rejected and never alters
                                    the setpoint. */
  double command_value;        /**< Setpoint copied unchanged to MuJoCo data->ctrl[actuator_id]. Its
                                    meaning is set by the MJCF actuator (motor, position, ...). */
  double bus_voltage_volts;    /**< Local ESC supply voltage after battery sag and wire drop. */
} YapsActuatorCommand;

/**
 * Per-body 6-DoF kinematic snapshot written by the native kernel after each step.
 *
 * Poses and velocities belong to the simulated time reported with them. See design invariant 4 for
 * the velocity frame.
 */
typedef struct YapsBodyState {
  uint32_t body_id;            /**< Stable body index (1-based MuJoCo dynamic body index). */
  uint32_t contact_flags;      /**< 1 if a geom of this body was in a contact in the most recent
                                    collision pass, else 0. Flex contacts have no geom and are
                                    not reported. */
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

/** Diagnostic telemetry written alongside the state snapshot after each batched step (32 bytes). */
typedef struct YapsStepStats {
  uint64_t total_substeps_executed;
  double simulated_time_seconds;
  uint32_t active_contact_count;
  uint32_t solver_iterations_used;          /**< Maximum over constraint islands, last substep. */
  uint32_t contact_buffer_full_warnings;    /**< mjWARN_CONTACTFULL count since the MJCF load. */
  uint32_t constraint_buffer_full_warnings; /**< mjWARN_CNSTRFULL count since the MJCF load. */
} YapsStepStats;

/** Position and velocity of one slide (m, m/s) or hinge (rad, rad/s) joint (24 bytes). */
typedef struct YapsJointState {
  uint32_t joint_id;           /**< MuJoCo joint id, as used by yaps_world_object_name(). */
  uint32_t reserved;           /**< Explicit padding to an 8-byte boundary; always 0. */
  double position;             /**< Joint coordinate (qpos), including the MJCF joint ref. */
  double velocity;
} YapsJointState;

/** Object counts of the loaded model (16 bytes). All are 0 when no model is loaded. */
typedef struct YapsModelInfo {
  uint32_t body_count;         /**< Dynamic bodies, which is every body except the world. */
  uint32_t joint_count;        /**< All joints, including free and ball joints. */
  uint32_t scalar_joint_count; /**< Slide and hinge joints, which YapsJointState reports. */
  uint32_t actuator_count;
} YapsModelInfo;

/** What an actuator does with its command (16 bytes). */
typedef struct YapsActuatorInfo {
  uint32_t joint_id;           /**< Joint it drives, or UINT32_MAX if it does not drive a joint. */
  uint32_t is_motor;           /**< 1 if the force is the command times the gear, as for the MJCF
                                    <motor>, else 0. */
  double gear;                 /**< First gear value, which scales the force on a joint. */
} YapsActuatorInfo;

/** Kinds of named model objects. */
typedef enum YapsObjectKind {
  YAPS_OBJECT_BODY = 0,        /**< Addressed by 0-based dynamic body index. */
  YAPS_OBJECT_JOINT = 1,       /**< Addressed by joint id. */
  YAPS_OBJECT_ACTUATOR = 2,    /**< Addressed by actuator id. */
  YAPS_OBJECT_GEOM = 3         /**< Addressed by geom id. */
} YapsObjectKind;

/** The place where a robot is deepest inside a part of the field (16 bytes). */
typedef struct YapsOverlap {
  int32_t geom_id;             /**< Geom of the field, or -1 if the robot touches none. */
  int32_t body_index;          /**< 0-based dynamic body of that geom, or -1 if it cannot move. */
  double depth_m;              /**< How deep the robot is inside it, 0 without a geom. */
} YapsOverlap;

/** One ray of a yaps_raycast_batch() call, in world coordinates (64 bytes). */
typedef struct YapsRaycastRequest {
  double origin[3];            /**< Start point in meters. */
  double direction[3];         /**< Any length above 1e-9. Distances are in meters regardless. */
  double max_distance_m;       /**< Finite and positive. Hits farther away count as misses. */
  int32_t exclude_body_id;     /**< MuJoCo body id (0 = world) whose own geoms the ray passes
                                    through, or -1 for none. Bodies attached to it still count. */
  uint32_t flags;              /**< At least one bit of YAPS_RAYCAST_GROUPS_MASK, and optionally
                                    YAPS_RAYCAST_HIT_STATIC. All other bits must be 0. */
} YapsRaycastRequest;

/** What one ray hit first (40 bytes). */
typedef struct YapsRaycastHit {
  double hit_distance_m;       /**< Distance from the origin, or -1 for a miss. */
  double normal[3];            /**< Unit surface normal in world axes, or zeros for a miss. */
  int32_t hit_geom_id;         /**< As used by yaps_world_object_name(), or -1 for a miss. */
  int32_t hit_body_id;         /**< MuJoCo body id as in YapsBodyState, 0 for the static world, or
                                    -1 for a miss. */
} YapsRaycastHit;

/**
 * Mass of a body and everything attached to it. Positions are in the frame of the body, in meters.
 */
typedef struct YapsMassProperties {
  double total_mass_kg;
  /** Common center of mass of the body and everything attached to it. */
  double total_center_m[3];
  /** Center of mass of the body alone, where yaps_world_set_body_wrench applies its force. */
  double own_center_m[3];
} YapsMassProperties;

/** Value of YapsRobotPlacement::middle_wheel_drop_m for a robot without a middle pair of wheels. */
#define YAPS_NO_MIDDLE_WHEELS (-1.0)

/** A robot to place in an arena (96 bytes). Strings are null-terminated UTF-8. */
typedef struct YapsRobotPlacement {
  const char* mjcf_xml;        /**< Complete MJCF document that contains the robot. */
  const char* asset_directory; /**< Folder that relative mesh and texture paths start from, or NULL. */
  const char* root_body;       /**< Name of the robot's root body. It needs a free joint. */
  const char* name_prefix;     /**< Put in front of every name the robot brings along. */
  double origin_x_m;           /**< World position of the root body frame, replacing the MJCF's. */
  double origin_y_m;
  double origin_z_m;
  double wheel_offset_x_m;     /**< Wheel centers are at +/- this distance from the origin. */
  double wheel_offset_y_m;
  double wheel_center_z_m;     /**< Height of the wheel centers in the root body frame. */
  double wheel_radius_m;
  /**
   * How much lower a middle pair of wheels is, less than wheel_radius_m, or YAPS_NO_MIDDLE_WHEELS.
   * Zero, also from a struct set to {0}, means six wheels at the same height.
   */
  double middle_wheel_drop_m;
} YapsRobotPlacement;

/**
 * Version of this interface. It goes up when a struct or a function changes, so that a caller built
 * for another version can stop before it calls anything else.
 */
#define YAPS_ABI_VERSION 3U

/** Returns the YAPS_ABI_VERSION this library was built with. Libraries before 2 do not have it. */
YAPS_API uint32_t yaps_abi_version(void);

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
 * and applying the world's configured gravity and fixed substep duration. Success clears a latched
 * YAPS_STATUS_SOLVER_DIVERGED state. Failure keeps the previously loaded model, and
 * yaps_world_last_error() then holds the MuJoCo parser or compiler message.
 *
 * @param world    Valid world handle.
 * @param mjcf_xml Null-terminated UTF-8 MJCF XML string.
 * @return YAPS_STATUS_OK on success, or an error status code.
 */
YAPS_API YapsStatusCode yaps_world_load_mjcf(YapsWorld* world, const char* mjcf_xml);

/**
 * Loads an arena and places one robot from its own MJCF document in it.
 *
 * Only the root body, its descendants and what refers to them (actuators, equalities, contact
 * exclusions, assets) are taken from the robot document. Its floor, lights and solver options are
 * left out, and the arena's options apply. Four or six massless, frictionless spheres are added to
 * the root body as wheels, because the drive forces assume that the chassis slides freely on the
 * carpet.
 *
 * Up to YAPS 0.12.0 this function had no _v2, and YapsRobotPlacement was 88 bytes. With the new name
 * an older JAR stops with an error. Otherwise this library would read past the end of its struct.
 *
 * Success and failure behave as for yaps_world_load_mjcf().
 *
 * @param world      Valid world handle.
 * @param arena_xml  Null-terminated UTF-8 MJCF XML string of the arena.
 * @param robot      Robot document and placement.
 * @return YAPS_STATUS_OK on success, or an error status code.
 */
YAPS_API YapsStatusCode yaps_world_load_mjcf_with_robot_v2(
    YapsWorld* world, const char* arena_xml, const YapsRobotPlacement* robot);

/**
 * Reads the object counts of the loaded model, for sizing buffers and looping over names.
 */
YAPS_API YapsStatusCode yaps_world_model_info(const YapsWorld* world, YapsModelInfo* out_info);

/**
 * Returns the MJCF name of a body, joint, actuator or geom.
 *
 * Meant for building name tables once after a load, not for use in a control loop.
 *
 * @return Null-terminated name, or "" if the object is unnamed or does not exist. Never NULL. The
 *     pointer stays valid until the next successful load or the world is destroyed.
 */
YAPS_API const char* yaps_world_object_name(
    const YapsWorld* world, YapsObjectKind kind, uint32_t index);

/**
 * Reads what an actuator does with its command, as compiled from the MJCF with its defaults.
 *
 * @return YAPS_STATUS_INVALID_ARGUMENT if the actuator does not exist.
 */
YAPS_API YapsStatusCode yaps_world_actuator_info(
    const YapsWorld* world, uint32_t actuator_id, YapsActuatorInfo* out_info);

/**
 * Reads the mass properties of a dynamic body and everything attached to it, at the current joint
 * positions.
 */
YAPS_API YapsStatusCode yaps_world_mass_properties(
    const YapsWorld* world, uint32_t body_index, YapsMassProperties* out_properties);

/**
 * Finds the part of the field that a robot would be deepest inside at a pose, with its joints where
 * they are now. The world does not change.
 *
 * Only geoms that can collide with the robot count. Floors (planes) are left out, and so are loose
 * objects, which are bodies with a free joint and everything attached to them.
 *
 * @param body_index  0-based dynamic body index of the robot's root body, which needs a free joint.
 * @param out_overlap Receives the deepest overlap.
 * @return YAPS_STATUS_OK whether or not there is an overlap, or an error status code.
 */
YAPS_API YapsStatusCode yaps_world_find_overlap(
    YapsWorld* world,
    uint32_t body_index,
    double pos_x_m,
    double pos_y_m,
    double pos_z_m,
    double quat_w,
    double quat_x,
    double quat_y,
    double quat_z,
    YapsOverlap* out_overlap);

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

/**
 * Teleports a free-joint rigid body to a world-frame pose and optionally zeroes its velocity.
 *
 * With zero_velocity == 0 the world-frame linear velocity is kept, and the spin is kept relative to
 * the body, so it turns with the new orientation. Call yaps_world_set_body_velocity() afterwards to
 * set a specific world-frame spin.
 */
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
 * Sets the world-frame linear and world-frame angular velocity of a free-joint rigid body.
 *
 * The linear velocity applies to the body frame origin. The angular velocity is rotated into
 * MuJoCo's body-local qvel convention using the body's current orientation, so set the pose first
 * when changing both.
 *
 * @param world      Valid world handle.
 * @param body_index 0-based dynamic body index.
 * @param vx_mps     World-frame linear velocity along +X in m/s.
 * @param vy_mps     World-frame linear velocity along +Y in m/s.
 * @param vz_mps     World-frame linear velocity along +Z in m/s.
 * @param wx_rps     World-frame angular velocity about +X in rad/s.
 * @param wy_rps     World-frame angular velocity about +Y in rad/s.
 * @param wz_rps     World-frame angular velocity about +Z in rad/s.
 * @return YAPS_STATUS_OK on success, or an error status code.
 */
YAPS_API YapsStatusCode yaps_world_set_body_velocity(
    YapsWorld* world, uint32_t body_index,
    double vx_mps, double vy_mps, double vz_mps,
    double wx_rps, double wy_rps, double wz_rps);

/** Number of values behind each geom in MuJoCo's mjModel.geom_fluid. */
#define YAPS_FLUID_VALUES 12U

/**
 * Gives a ball a Magnus lift that levels off at high spin, instead of the one MuJoCo calculates.
 *
 * MuJoCo's own lift grows with the spin without a limit. This one has the lift coefficient
 * C_L = max_lift_coefficient * (1 - exp(-lift_slope * S)) with S = radius * spin / airspeed, and the
 * force 0.5 * density * pi * radius^2 * C_L * airspeed / spin * (spin x velocity). Drag, spin decay
 * and gravity compensation of the MJCF stay as they are.
 *
 * The call sets the Magnus coefficient geom_fluid[5] of the ball to 0. It also moves the added mass,
 * which is half the mass of the displaced air, from geom_fluid[6..8] to the inertia of the ball.
 * MuJoCo would turn it into a force of -0.5 * density * volume * (spin x velocity), and push a fast
 * spinning ball the wrong way.
 *
 * It lasts until the next successful load. A second call for the same body replaces the first one.
 *
 * @param world                Valid world handle.
 * @param body_index           0-based dynamic body index. The body needs a free joint, and one sphere
 *     centered on it as its only geom.
 * @param max_lift_coefficient Lift coefficient at endless spin, 0 or more.
 * @param lift_slope           How fast the lift levels off, above 0.
 * @return YAPS_STATUS_OK on success. YAPS_STATUS_INVALID_ARGUMENT, with a message in
 *     yaps_world_last_error(), if the body is not such a ball, the MJCF has no air density, or it
 *     selects the RK4 integrator.
 */
YAPS_API YapsStatusCode yaps_world_set_ball_lift(
    YapsWorld* world, uint32_t body_index, double max_lift_coefficient, double lift_slope);

/**
 * Reads the fluid coefficients that MuJoCo uses for the first geom of a body, for checks and tests.
 *
 * Value 0 switches the ellipsoid model on. Values 1 to 5 are the MJCF fluidcoef: blunt drag, slender
 * drag, angular drag, Kutta lift and Magnus lift. Values 6 to 11 are the added mass and inertia.
 *
 * @param world      Valid world handle.
 * @param body_index 0-based dynamic body index.
 * @param out_values Receives YAPS_FLUID_VALUES values.
 * @return YAPS_STATUS_OK on success, or YAPS_STATUS_INVALID_ARGUMENT without such a body or geom.
 */
YAPS_API YapsStatusCode yaps_world_read_fluid_coefficients(
    const YapsWorld* world, uint32_t body_index, double* out_values);

/**
 * Advances the physics world synchronously by step_seconds using fixed internal substeps.
 *
 * IMPORTANT FOR JAVA 25 FFM: Do NOT bind this function with Linker.Option.critical().
 *
 * @param world           Valid world handle.
 * @param step_seconds    Finite positive duration of at most 10 seconds, rounded to a whole number of
 *     substeps (min 1).
 * @param commands        Actuator commands, or NULL when command_count is 0.
 * @param command_count   Number of commands.
 * @param out_body_states Receives one state per dynamic body.
 * @param body_capacity   Length of out_body_states.
 * @param out_body_count  Receives the number of states written.
 * @param out_joint_states Receives one state per slide or hinge joint, in joint id order, or NULL to
 *     skip joints.
 * @param joint_capacity  Length of out_joint_states.
 * @param out_stats       Optional diagnostics; written only on YAPS_STATUS_OK.
 * @return YAPS_STATUS_OK on success. YAPS_STATUS_INVALID_ARGUMENT if step_seconds is over 10 seconds.
 *     YAPS_STATUS_CAPACITY_EXCEEDED if the model has more dynamic
 *     bodies than body_capacity, or more slide and hinge joints than joint_capacity when
 *     out_joint_states is not NULL; the world is then not advanced. YAPS_STATUS_SOLVER_DIVERGED, with
 *     *out_body_count set to 0, if MuJoCo raised mjWARN_BADQPOS, mjWARN_BADQVEL or mjWARN_BADQACC;
 *     every later step fails the same way until yaps_world_load_mjcf() succeeds.
 */
YAPS_API YapsStatusCode yaps_world_step(
    YapsWorld* world,
    double step_seconds,
    const YapsActuatorCommand* commands,
    uint32_t command_count,
    YapsBodyState* out_body_states,
    uint32_t body_capacity,
    uint32_t* out_body_count,
    YapsJointState* out_joint_states,
    uint32_t joint_capacity,
    YapsStepStats* out_stats);

/**
 * Reads the current body states without advancing time.
 *
 * Kinematics are recomputed first if a pose or velocity setter ran since the last step. Contact
 * flags still describe the most recent collision pass.
 *
 * @param world           Valid world handle.
 * @param out_body_states Receives one state per dynamic body.
 * @param body_capacity   Length of out_body_states.
 * @param out_body_count  Receives the number of states written.
 * @return YAPS_STATUS_OK on success, or an error status code as for yaps_world_step().
 */
YAPS_API YapsStatusCode yaps_world_read_body_states(
    YapsWorld* world,
    YapsBodyState* out_body_states,
    uint32_t body_capacity,
    uint32_t* out_body_count);

/**
 * Reads the current slide and hinge joint states without advancing time.
 *
 * @param world            Valid world handle.
 * @param out_joint_states Receives one state per slide or hinge joint, in joint id order.
 * @param joint_capacity   Length of out_joint_states.
 * @param out_joint_count  Receives the number of states written.
 * @return YAPS_STATUS_OK on success, or an error status code as for yaps_world_step().
 */
YAPS_API YapsStatusCode yaps_world_read_joint_states(
    YapsWorld* world,
    YapsJointState* out_joint_states,
    uint32_t joint_capacity,
    uint32_t* out_joint_count);

/**
 * Casts many rays in one call, for simulated beam breaks, range finders and LiDARs. The world does
 * not change, and the call allocates no memory.
 *
 * Kinematics are recomputed first if a pose or velocity setter ran since the last step. Rays pass
 * through flexes and through geoms whose color or material has an alpha of 0. A ray that starts
 * inside a geom hits its far side.
 *
 * Without a loaded model, or without MuJoCo, every ray misses.
 *
 * @param world     Valid world handle.
 * @param requests  Rays to cast, or NULL when ray_count is 0.
 * @param ray_count Length of requests and of out_hits.
 * @param out_hits  Receives one result per ray, in the same order; written only on YAPS_STATUS_OK.
 * @return YAPS_STATUS_OK on success. YAPS_STATUS_NON_FINITE_INPUT or YAPS_STATUS_INVALID_ARGUMENT if
 *     any ray is invalid; yaps_world_last_error() then names the ray. YAPS_STATUS_SOLVER_DIVERGED as
 *     for yaps_world_step().
 */
YAPS_API YapsStatusCode yaps_raycast_batch(
    YapsWorld* world,
    const YapsRaycastRequest* requests,
    uint32_t ray_count,
    YapsRaycastHit* out_hits);

/**
 * Describes why the most recent load, step, state read or raycast on this world failed.
 *
 * @param world World handle, or NULL.
 * @return Null-terminated message, or "" when there is none. Never NULL. The pointer stays valid
 *     until the next call on this world.
 */
YAPS_API const char* yaps_world_last_error(const YapsWorld* world);

#ifdef __cplusplus
}
#endif

#endif /* YAPS_PHYSICS_ABI_H */
