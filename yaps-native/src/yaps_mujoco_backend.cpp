// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yaps/yaps_physics_abi.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <string>
#include <thread>
#include <vector>

#include "yaps_fpu_guard.hpp"

#if defined(YAPS_WITH_MUJOCO)
#include <mujoco/mujoco.h>
#endif

namespace {

constexpr double MIN_SUBSTEP_SECONDS = 1e-5;
constexpr double MAX_SUBSTEP_SECONDS = 0.02;
// Longest yaps_world_step(). Keeps the substep count far inside a long long, and returns an error
// for a timestamp or microseconds given by mistake instead of simulating for hours.
constexpr double MAX_STEP_SECONDS = 10.0;

// NativePhysicsBridge.java mirrors these layouts by byte offset.
static_assert(sizeof(YapsWorldConfig) == 40U && offsetof(YapsWorldConfig, worker_threads) == 32U);
static_assert(sizeof(YapsActuatorCommand) == 24U);
static_assert(sizeof(YapsBodyState) == 112U);
static_assert(sizeof(YapsJointState) == 24U);
static_assert(sizeof(YapsModelInfo) == 16U);
static_assert(sizeof(void*) != 8U || (sizeof(YapsRobotPlacement) == 96U &&
                                      offsetof(YapsRobotPlacement, origin_x_m) == 32U));
static_assert(sizeof(YapsStepStats) == 32U &&
              offsetof(YapsStepStats, contact_buffer_full_warnings) == 24U);

// Every other offset. Swapping two fields of the same type changes no size, so the checks above
// would not notice it.
static_assert(offsetof(YapsWorldConfig, gravity_z_meters_per_sec_sq) == 0U &&
              offsetof(YapsWorldConfig, substep_seconds) == 8U &&
              offsetof(YapsWorldConfig, deterministic_seed) == 16U &&
              offsetof(YapsWorldConfig, max_bodies) == 24U &&
              offsetof(YapsWorldConfig, max_actuators) == 28U &&
              offsetof(YapsWorldConfig, reserved) == 36U);
static_assert(offsetof(YapsActuatorCommand, actuator_id) == 0U &&
              offsetof(YapsActuatorCommand, control_mode) == 4U &&
              offsetof(YapsActuatorCommand, command_value) == 8U &&
              offsetof(YapsActuatorCommand, bus_voltage_volts) == 16U);
static_assert(offsetof(YapsBodyState, body_id) == 0U &&
              offsetof(YapsBodyState, contact_flags) == 4U &&
              offsetof(YapsBodyState, position_x_meters) == 8U &&
              offsetof(YapsBodyState, position_y_meters) == 16U &&
              offsetof(YapsBodyState, position_z_meters) == 24U &&
              offsetof(YapsBodyState, quaternion_w) == 32U &&
              offsetof(YapsBodyState, quaternion_x) == 40U &&
              offsetof(YapsBodyState, quaternion_y) == 48U &&
              offsetof(YapsBodyState, quaternion_z) == 56U);
static_assert(offsetof(YapsBodyState, linear_velocity_x_mps) == 64U &&
              offsetof(YapsBodyState, linear_velocity_y_mps) == 72U &&
              offsetof(YapsBodyState, linear_velocity_z_mps) == 80U &&
              offsetof(YapsBodyState, angular_velocity_x_rps) == 88U &&
              offsetof(YapsBodyState, angular_velocity_y_rps) == 96U &&
              offsetof(YapsBodyState, angular_velocity_z_rps) == 104U);
static_assert(offsetof(YapsStepStats, total_substeps_executed) == 0U &&
              offsetof(YapsStepStats, simulated_time_seconds) == 8U &&
              offsetof(YapsStepStats, active_contact_count) == 16U &&
              offsetof(YapsStepStats, solver_iterations_used) == 20U &&
              offsetof(YapsStepStats, constraint_buffer_full_warnings) == 28U);
static_assert(offsetof(YapsJointState, joint_id) == 0U &&
              offsetof(YapsJointState, reserved) == 4U &&
              offsetof(YapsJointState, position) == 8U &&
              offsetof(YapsJointState, velocity) == 16U);
static_assert(offsetof(YapsModelInfo, body_count) == 0U &&
              offsetof(YapsModelInfo, joint_count) == 4U &&
              offsetof(YapsModelInfo, scalar_joint_count) == 8U &&
              offsetof(YapsModelInfo, actuator_count) == 12U);
static_assert(sizeof(YapsActuatorInfo) == 16U && offsetof(YapsActuatorInfo, joint_id) == 0U &&
              offsetof(YapsActuatorInfo, is_motor) == 4U && offsetof(YapsActuatorInfo, gear) == 8U);
static_assert(sizeof(void*) != 8U || (offsetof(YapsRobotPlacement, mjcf_xml) == 0U &&
                                      offsetof(YapsRobotPlacement, asset_directory) == 8U &&
                                      offsetof(YapsRobotPlacement, root_body) == 16U &&
                                      offsetof(YapsRobotPlacement, name_prefix) == 24U &&
                                      offsetof(YapsRobotPlacement, origin_y_m) == 40U &&
                                      offsetof(YapsRobotPlacement, origin_z_m) == 48U &&
                                      offsetof(YapsRobotPlacement, wheel_offset_x_m) == 56U &&
                                      offsetof(YapsRobotPlacement, wheel_offset_y_m) == 64U &&
                                      offsetof(YapsRobotPlacement, wheel_center_z_m) == 72U &&
                                      offsetof(YapsRobotPlacement, wheel_radius_m) == 80U &&
                                      offsetof(YapsRobotPlacement, middle_wheel_drop_m) == 88U));
// Java reads this one as an array of seven doubles.
static_assert(sizeof(YapsMassProperties) == 56U &&
              offsetof(YapsMassProperties, total_mass_kg) == 0U &&
              offsetof(YapsMassProperties, total_center_m) == 8U &&
              offsetof(YapsMassProperties, own_center_m) == 32U);

// Java passes and receives both enums as a 32-bit int, and repeats these values.
static_assert(sizeof(YapsStatusCode) == 4U && sizeof(YapsObjectKind) == 4U);
static_assert(YAPS_STATUS_OK == 0 && YAPS_STATUS_INVALID_ARGUMENT == 1 &&
              YAPS_STATUS_NON_FINITE_INPUT == 2 &&
              YAPS_STATUS_CAPACITY_EXCEEDED == 5 && YAPS_STATUS_SOLVER_DIVERGED == 6);
static_assert(YAPS_OBJECT_BODY == 0 && YAPS_OBJECT_JOINT == 1 && YAPS_OBJECT_ACTUATOR == 2 &&
              YAPS_OBJECT_GEOM == 3);
static_assert(sizeof(YapsOverlap) == 16U && offsetof(YapsOverlap, geom_id) == 0U &&
              offsetof(YapsOverlap, body_index) == 4U && offsetof(YapsOverlap, depth_m) == 8U);
static_assert(sizeof(YapsRaycastRequest) == 64U && alignof(YapsRaycastRequest) == 8U &&
              offsetof(YapsRaycastRequest, origin) == 0U &&
              offsetof(YapsRaycastRequest, direction) == 24U &&
              offsetof(YapsRaycastRequest, max_distance_m) == 48U &&
              offsetof(YapsRaycastRequest, exclude_body_id) == 56U &&
              offsetof(YapsRaycastRequest, flags) == 60U);
static_assert(sizeof(YapsRaycastHit) == 40U && alignof(YapsRaycastHit) == 8U &&
              offsetof(YapsRaycastHit, hit_distance_m) == 0U &&
              offsetof(YapsRaycastHit, normal) == 8U &&
              offsetof(YapsRaycastHit, hit_geom_id) == 32U &&
              offsetof(YapsRaycastHit, hit_body_id) == 36U);
static_assert(YAPS_FLUID_VALUES == 12U);
static_assert(YAPS_LAST_ERROR_CAPACITY == 1024U && YAPS_MAX_WORKER_THREADS == 64U);

bool is_valid_config(const YapsWorldConfig& config) noexcept {
  return std::isfinite(config.gravity_z_meters_per_sec_sq) &&
         std::isfinite(config.substep_seconds) &&
         config.substep_seconds >= MIN_SUBSTEP_SECONDS &&
         config.substep_seconds <= MAX_SUBSTEP_SECONDS &&
         config.max_bodies > 0;
}

#if defined(YAPS_WITH_MUJOCO)
static_assert(mjNFLUID == YAPS_FLUID_VALUES);

/** First index of the Magnus coefficient and of the three added masses in a geom's fluid values. */
constexpr std::size_t FLUID_MAGNUS = 5U;
constexpr std::size_t FLUID_ADDED_MASS = 6U;

/** A ball whose Magnus lift comes from apply_ball_lift() instead of MuJoCo. */
struct BallLift {
  std::size_t body;
  std::size_t dof;
  double radius_m;
  double max_lift_coefficient;
  double lift_slope;
};
#endif

}  // namespace

struct YapsWorld {
  YapsWorldConfig config{};
  uint64_t total_substeps{0};
  double simulated_time_seconds{0.0};
#if defined(YAPS_WITH_MUJOCO)
  mjModel* model{nullptr};
  mjData* data{nullptr};
  uint32_t scalar_joint_count{0};
  /** Set when MuJoCo reports a bad state; only a successful MJCF load clears it. */
  bool diverged{false};
  /** True when qpos or qvel changed after the derived body kinematics were last computed. */
  bool kinematics_dirty{false};
  std::vector<BallLift> ball_lifts;
#endif
  char last_error[YAPS_LAST_ERROR_CAPACITY]{};

  ~YapsWorld() {
#if defined(YAPS_WITH_MUJOCO)
    if (data != nullptr) {
      mju_threadpool(data, 0);
      mj_deleteData(data);
      data = nullptr;
    }
    if (model != nullptr) {
      mj_deleteModel(model);
      model = nullptr;
    }
#endif
  }
};

namespace {

void clear_error(YapsWorld& world) noexcept { world.last_error[0] = '\0'; }

/** Appends text to the world's error message, truncating at the buffer capacity. */
void append_error(YapsWorld& world, const char* text) noexcept {
  std::size_t end = 0;
  while (world.last_error[end] != '\0') {
    ++end;
  }
  while (*text != '\0' && end + 1U < sizeof(world.last_error)) {
    world.last_error[end++] = *text++;
  }
  world.last_error[end] = '\0';
}

/** Replaces the world's error message with "<prefix><detail>". */
void set_error(YapsWorld& world, const char* prefix, const char* detail) noexcept {
  clear_error(world);
  append_error(world, prefix);
  append_error(world, detail);
}

void append_error(YapsWorld& world, uint64_t value) noexcept {
  char digits[24] = {};  // A uint64_t has at most 20 decimal digits.
  std::to_chars(digits, digits + sizeof(digits) - 1U, value);
  append_error(world, digits);
}

constexpr double MIN_RAY_DIRECTION_LENGTH = 1e-9;
constexpr YapsRaycastHit RAYCAST_MISS{-1.0, {0.0, 0.0, 0.0}, -1, -1};

/** Largest absolute component. Unlike the length, it cannot overflow. */
double max_abs3(const double (&v)[3]) noexcept {
  return std::max({std::abs(v[0]), std::abs(v[1]), std::abs(v[2])});
}

/** Checks everything about a ray that does not depend on the model. Records an error if it fails. */
YapsStatusCode check_ray(YapsWorld& world, const YapsRaycastRequest& ray, uint32_t index) noexcept {
  const auto finite = [](double v) { return std::isfinite(v); };
  YapsStatusCode status = YAPS_STATUS_INVALID_ARGUMENT;
  const char* problem = nullptr;
  if (!std::all_of(ray.origin, ray.origin + 3, finite) ||
      !std::all_of(ray.direction, ray.direction + 3, finite) || !finite(ray.max_distance_m)) {
    status = YAPS_STATUS_NON_FINITE_INPUT;
    problem = " contains NaN or Inf";
  } else if (max_abs3(ray.direction) <= MIN_RAY_DIRECTION_LENGTH) {
    problem = " has no direction";
  } else if (ray.max_distance_m <= 0.0) {
    problem = " needs a positive max_distance_m";
  } else if ((ray.flags & YAPS_RAYCAST_GROUPS_MASK) == 0U) {
    problem = " can hit no geom group";
  } else if ((ray.flags & ~(YAPS_RAYCAST_GROUPS_MASK | YAPS_RAYCAST_HIT_STATIC)) != 0U) {
    problem = " has unknown flags";
  } else {
    return YAPS_STATUS_OK;
  }
  set_error(world, "ray ", "");
  append_error(world, uint64_t{index});
  append_error(world, problem);
  return status;
}

#if defined(YAPS_WITH_MUJOCO)

/** Casts one ray that has passed check_ray(). */
YapsRaycastHit cast_ray(const mjModel& model, const mjData& data,
                        const YapsRaycastRequest& ray) noexcept {
  static_assert(mjNGROUP == 6, "YAPS_RAYCAST_GROUPS_MASK has one bit per geom group");
  mjtByte groups[mjNGROUP];
  for (unsigned group = 0; group < mjNGROUP; ++group) {
    groups[group] = static_cast<mjtByte>((ray.flags >> group) & 1U);
  }
  // mj_ray measures in multiples of the direction vector, so a unit vector gives meters.
  mjtNum direction[3];
  mju_scl3(direction, ray.direction, 1.0 / max_abs3(ray.direction));
  mju_normalize3(direction);

  YapsRaycastHit hit = RAYCAST_MISS;
  int geom_id = -1;
  hit.hit_distance_m =
      mj_ray(&model, &data, ray.origin, direction, groups,
             (ray.flags & YAPS_RAYCAST_HIT_STATIC) != 0U, ray.exclude_body_id, &geom_id, hit.normal);
  if (geom_id < 0 || hit.hit_distance_m > ray.max_distance_m) {
    return RAYCAST_MISS;
  }
  hit.hit_geom_id = geom_id;
  hit.hit_body_id = model.geom_bodyid[geom_id];
  return hit;
}

/** Below this body count the automatic setting stays single-threaded. */
constexpr int AUTO_POOL_MIN_BODIES = 17;
constexpr int AUTO_POOL_MAX_THREADS = 8;

int resolve_worker_threads(uint32_t requested, int body_count) noexcept {
  if (requested > 0U) {
    return static_cast<int>(requested);  // Bounded by YAPS_MAX_WORKER_THREADS at world creation.
  }
  if (body_count < AUTO_POOL_MIN_BODIES) {
    return 1;
  }
  return std::clamp(static_cast<int>(std::thread::hardware_concurrency() / 2U), 1,
                    AUTO_POOL_MAX_THREADS);
}

uint32_t dynamic_body_count(const mjModel& model) noexcept {
  return model.nbody > 1 ? static_cast<uint32_t>(model.nbody - 1) : 0U;
}

/** Returns the free joint of a 0-based dynamic body, or -1 if the body has none. */
int find_free_joint(const mjModel& model, uint32_t body_index) noexcept {
  if (body_index >= dynamic_body_count(model)) {
    return -1;
  }
  const int body_id = static_cast<int>(body_index) + 1;
  if (model.body_jntnum[body_id] < 1) {
    return -1;
  }
  const int joint_id = model.body_jntadr[body_id];
  return model.jnt_type[joint_id] == mjJNT_FREE ? joint_id : -1;
}

/** Recomputes body poses and velocities from the current qpos and qvel. */
void refresh_kinematics(YapsWorld& world) noexcept {
  mj_kinematics(world.model, world.data);
  mj_comPos(world.model, world.data);
  mj_comVel(world.model, world.data);
  world.kinematics_dirty = false;
}

/** Returns the root of the tree a geom belongs to, 0 for the static world. */
int root_body_of(const mjModel& model, int geom_id) noexcept {
  return model.body_rootid[model.geom_bodyid[geom_id]];
}

/** Reads the deepest contact between a robot and the field from the last collision pass. */
YapsOverlap deepest_field_contact(const mjModel& model, const mjData& data, int robot) noexcept {
  YapsOverlap deepest{-1, -1, 0.0};
  for (int i = 0; i < data.ncon; ++i) {
    const mjContact& contact = data.contact[i];
    if (contact.geom[0] < 0 || contact.geom[1] < 0) {
      continue;  // A flex has no geom.
    }
    const bool robot_is_first = root_body_of(model, contact.geom[0]) == robot;
    const int other = contact.geom[robot_is_first ? 1 : 0];
    const int own = contact.geom[robot_is_first ? 0 : 1];
    const int other_root = root_body_of(model, other);
    if (root_body_of(model, own) != robot || other_root == robot ||
        model.geom_type[other] == mjGEOM_PLANE) {
      continue;
    }
    if (other_root > 0 &&
        find_free_joint(model, static_cast<uint32_t>(other_root - 1)) >= 0) {
      continue;  // A game piece or another loose object.
    }
    if (-contact.dist > deepest.depth_m) {
      deepest = {other, model.geom_bodyid[other] - 1, -contact.dist};
    }
  }
  return deepest;
}

/** Latches the world as diverged and records the cause if MuJoCo flagged a bad state. */
bool latch_divergence(YapsWorld& world) noexcept {
  const mjWarningStat* warnings = world.data->warning;
  const char* name = nullptr;
  int index = 0;
  if (warnings[mjWARN_BADQPOS].number > 0) {
    name = "mjWARN_BADQPOS (NaN, Inf or huge position) at qpos index ";
    index = warnings[mjWARN_BADQPOS].lastinfo;
  } else if (warnings[mjWARN_BADQVEL].number > 0) {
    name = "mjWARN_BADQVEL (NaN, Inf or huge velocity) at DOF ";
    index = warnings[mjWARN_BADQVEL].lastinfo;
  } else if (warnings[mjWARN_BADQACC].number > 0) {
    name = "mjWARN_BADQACC (NaN, Inf or huge acceleration) at DOF ";
    index = warnings[mjWARN_BADQACC].lastinfo;
  } else {
    return false;
  }
  world.diverged = true;
  set_error(world, "solver diverged: ", name);
  append_error(world, static_cast<uint64_t>(std::max(index, 0)));
  append_error(world, " during substep ");
  append_error(world, world.total_substeps);
  append_error(world, "; reload the MJCF to recover");
  return true;
}

/** Returns why a body cannot get its own lift, or null if it can. */
const char* find_ball_problem(const mjModel& model, uint32_t body_index) noexcept {
  if (find_free_joint(model, body_index) < 0) {
    return "a ball with its own lift needs a free joint";
  }
  const std::size_t body = body_index + 1U;
  const int geom = model.body_geomadr[body];
  if (model.body_geomnum[body] != 1 || model.geom_type[geom] != mjGEOM_SPHERE ||
      mju_norm3(model.geom_pos + static_cast<std::size_t>(geom) * 3U) > 1e-9) {
    return "a ball with its own lift needs one sphere centered on its body as its only geom";
  }
  if (model.opt.density <= 0.0) {
    return "a ball with its own lift needs an air density above 0 in the MJCF";
  }
  if (model.opt.integrator == mjINT_RK4) {
    return "a ball with its own lift does not work with the RK4 integrator";
  }
  return nullptr;
}

/**
 * Applies the lift of every registered ball at the current velocities, between mj_step1() and
 * mj_step2(). Adds to qfrc_applied, which yaps_world_step() clears once per substep.
 */
void apply_ball_lift(const mjModel& model, mjData& data, const std::vector<BallLift>& balls) noexcept {
  constexpr double MIN_MAGNITUDE = 1e-9;  // As in ProjectileAerodynamicsModel.java.
  for (const BallLift& ball : balls) {
    mjtNum airspeed[3];
    mjtNum spin[3];
    mju_sub3(airspeed, data.qvel + ball.dof, model.opt.wind);
    // A free joint has its spin in body axes, and its force and velocity in world axes.
    mju_mulMatVec3(spin, data.xmat + ball.body * 9U, data.qvel + ball.dof + 3U);
    const double speed = mju_norm3(airspeed);
    const double spin_rate = mju_norm3(spin);
    if (speed <= MIN_MAGNITUDE || spin_rate <= MIN_MAGNITUDE) {
      continue;
    }
    const double spin_ratio = ball.radius_m * spin_rate / speed;
    const double lift = ball.max_lift_coefficient * -std::expm1(-ball.lift_slope * spin_ratio);
    const double area = mjPI * ball.radius_m * ball.radius_m;
    mjtNum direction[3];
    mju_cross(direction, spin, airspeed);
    // The sphere is centered on the body, so the force has no torque.
    mju_addToScl3(data.qfrc_applied + ball.dof, direction,
                  0.5 * model.opt.density * area * lift * speed / spin_rate);
  }
}

/** Highest iteration count over constraint islands; slot 0 holds a solve without islands. */
uint32_t max_solver_iterations(const mjData& data) noexcept {
  const int islands = std::clamp(data.nisland, 1, static_cast<int>(mjNISLAND));
  const int iterations = *std::max_element(data.solver_niter, data.solver_niter + islands);
  return static_cast<uint32_t>(std::max(iterations, 0));
}

/** Checks that every dynamic body fits in the caller's buffer. */
bool fits_body_capacity(YapsWorld& world, uint32_t body_capacity) noexcept {
  const uint32_t body_count = dynamic_body_count(*world.model);
  if (body_count <= body_capacity) {
    return true;
  }
  set_error(world, "body state buffer too small: model has ", "");
  append_error(world, uint64_t{body_count});
  append_error(world, " dynamic bodies but capacity is ");
  append_error(world, uint64_t{body_capacity});
  return false;
}

/** Writes one state per dynamic body. The caller has already checked the buffer capacity. */
uint32_t write_body_states(const YapsWorld& world, YapsBodyState* out_body_states) noexcept {
  const mjModel& model = *world.model;
  const mjData& data = *world.data;
  const uint32_t body_count = dynamic_body_count(model);

  for (uint32_t idx = 0; idx < body_count; ++idx) {
    const int body_id = static_cast<int>(idx) + 1;
    // mjOBJ_XBODY measures at the body frame origin, the same point as xpos. mjOBJ_BODY would
    // measure at the center of mass.
    mjtNum vel6[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    mj_objectVelocity(&model, &data, mjOBJ_XBODY, body_id, vel6, 0);

    YapsBodyState& dst = out_body_states[idx];
    dst.body_id = static_cast<uint32_t>(body_id);
    dst.contact_flags = 0U;
    dst.position_x_meters = data.xpos[3 * body_id + 0];
    dst.position_y_meters = data.xpos[3 * body_id + 1];
    dst.position_z_meters = data.xpos[3 * body_id + 2];
    dst.quaternion_w = data.xquat[4 * body_id + 0];
    dst.quaternion_x = data.xquat[4 * body_id + 1];
    dst.quaternion_y = data.xquat[4 * body_id + 2];
    dst.quaternion_z = data.xquat[4 * body_id + 3];
    dst.angular_velocity_x_rps = vel6[0];
    dst.angular_velocity_y_rps = vel6[1];
    dst.angular_velocity_z_rps = vel6[2];
    dst.linear_velocity_x_mps = vel6[3];
    dst.linear_velocity_y_mps = vel6[4];
    dst.linear_velocity_z_mps = vel6[5];
  }

  for (int i = 0; i < data.ncon; ++i) {
    for (const int geom_id : data.contact[i].geom) {
      // A flex side of a contact has geom id -1; body 0 is the static world.
      const int body_id = geom_id >= 0 ? model.geom_bodyid[geom_id] : 0;
      if (body_id > 0) {
        out_body_states[body_id - 1].contact_flags = 1U;
      }
    }
  }
  return body_count;
}

bool is_scalar_joint(const mjModel& model, int joint_id) noexcept {
  return model.jnt_type[joint_id] == mjJNT_SLIDE || model.jnt_type[joint_id] == mjJNT_HINGE;
}

uint32_t count_scalar_joints(const mjModel& model) noexcept {
  uint32_t count = 0;
  for (int id = 0; id < model.njnt; ++id) {
    count += is_scalar_joint(model, id) ? 1U : 0U;
  }
  return count;
}

/** Checks that every slide and hinge joint fits in the caller's buffer. */
bool fits_joint_capacity(YapsWorld& world, uint32_t joint_capacity) noexcept {
  if (world.scalar_joint_count <= joint_capacity) {
    return true;
  }
  set_error(world, "joint state buffer too small: model has ", "");
  append_error(world, uint64_t{world.scalar_joint_count});
  append_error(world, " slide and hinge joints but capacity is ");
  append_error(world, uint64_t{joint_capacity});
  return false;
}

/** Writes one state per slide or hinge joint. The caller has already checked the capacity. */
void write_joint_states(const YapsWorld& world, YapsJointState* out_joint_states) noexcept {
  const mjModel& model = *world.model;
  uint32_t slot = 0;
  for (int id = 0; id < model.njnt; ++id) {
    if (is_scalar_joint(model, id)) {
      YapsJointState& dst = out_joint_states[slot++];
      dst.joint_id = static_cast<uint32_t>(id);
      dst.reserved = 0U;
      dst.position = world.data->qpos[model.jnt_qposadr[id]];
      dst.velocity = world.data->qvel[model.jnt_dofadr[id]];
    }
  }
}

struct SpecDeleter {
  void operator()(mjSpec* spec) const noexcept { mj_deleteSpec(spec); }
};
using SpecPtr = std::unique_ptr<mjSpec, SpecDeleter>;

/** Parses an MJCF string. On failure, records an error and returns null. */
SpecPtr parse_mjcf(YapsWorld& world, const char* xml, const char* error_prefix) {
  char error_buffer[YAPS_LAST_ERROR_CAPACITY] = {};
  SpecPtr spec(mj_parseXMLString(xml, nullptr, error_buffer, sizeof(error_buffer)));
  if (!spec) {
    set_error(world, error_prefix, error_buffer);
  }
  return spec;
}

/** Compiles a spec and makes it the world's model. On failure the previous model stays. */
YapsStatusCode install_spec(YapsWorld& world, mjSpec* spec) {
  mjModel* compiled_model = mj_compile(spec, nullptr);
  if (compiled_model == nullptr) {
    const char* compile_error = mjs_getError(spec);
    set_error(world, "MJCF compile error: ",
              compile_error != nullptr ? compile_error : "no detail available");
    return YAPS_STATUS_BACKEND_FAILURE;
  }

  compiled_model->opt.timestep = world.config.substep_seconds;
  compiled_model->opt.gravity[0] = 0.0;
  compiled_model->opt.gravity[1] = 0.0;
  compiled_model->opt.gravity[2] = world.config.gravity_z_meters_per_sec_sq;

  mjData* compiled_data = mj_makeData(compiled_model);
  if (compiled_data == nullptr) {
    mj_deleteModel(compiled_model);
    set_error(world, "mj_makeData could not allocate the simulation state", "");
    return YAPS_STATUS_OUT_OF_MEMORY;
  }

  const int worker_threads =
      resolve_worker_threads(world.config.worker_threads, static_cast<int>(compiled_model->nbody));
  if (worker_threads > 1) {
    mju_threadpool(compiled_data, worker_threads);
  }
  mj_forward(compiled_model, compiled_data);

  if (world.data != nullptr) {
    mju_threadpool(world.data, 0);
    mj_deleteData(world.data);
  }
  if (world.model != nullptr) {
    mj_deleteModel(world.model);
  }
  world.model = compiled_model;
  world.data = compiled_data;
  world.scalar_joint_count = count_scalar_joints(*compiled_model);
  world.diverged = false;
  world.kinematics_dirty = false;
  world.ball_lifts.clear();
  world.total_substeps = 0;
  world.simulated_time_seconds = 0.0;
  return YAPS_STATUS_OK;
}

/** Makes a relative asset folder of an MJCF compiler element start from the robot's folder. */
void anchor_directory(mjString* directory, const char* base) {
  const std::string current = mjs_getString(directory);
  const bool absolute = !current.empty() && (current[0] == '/' || current[0] == '\\' ||
                                             (current.size() > 1U && current[1] == ':'));
  if (!absolute) {
    mjs_setString(directory, (std::string(base) + "/" + current).c_str());
  }
}

/**
 * Adds the spheres the robot slides on: one at each corner, and for a tank drive a lower pair in the
 * middle. Like the wheels of the built-in chassis, they only push: traction is applied as a wrench,
 * and a small friction can keep the solver from converging.
 */
void add_wheel_contacts(mjsBody* root, const YapsRobotPlacement& robot) {
  for (const double side_x : {1.0, -1.0, 0.0}) {
    const bool middle = side_x == 0.0;
    if (middle && robot.middle_wheel_drop_m < 0.0) {
      continue;
    }
    for (const double side_y : {1.0, -1.0}) {
      mjsGeom* wheel = mjs_addGeom(root, nullptr);
      wheel->type = mjGEOM_SPHERE;
      wheel->size[0] = robot.wheel_radius_m;
      wheel->pos[0] = side_x * robot.wheel_offset_x_m;
      wheel->pos[1] = side_y * robot.wheel_offset_y_m;
      wheel->pos[2] = robot.wheel_center_z_m - (middle ? robot.middle_wheel_drop_m : 0.0);
      wheel->mass = 0.0;  // The robot's MJCF already accounts for its wheels.
      wheel->condim = 1;
      wheel->priority = 2;  // Above the carpet, whose contacts have friction.
      wheel->solref[0] = 0.024;
      wheel->solref[1] = 1.0;
    }
  }
}

/** Moves the robot's body tree from its own spec into the arena. */
YapsStatusCode attach_robot(YapsWorld& world, mjSpec* arena, mjSpec* source,
                            const YapsRobotPlacement& robot) {
  mjsBody* root = mjs_findBody(source, robot.root_body);
  if (root == nullptr) {
    set_error(world, "robot MJCF has no body named ", robot.root_body);
    return YAPS_STATUS_BACKEND_FAILURE;
  }
  const mjsJoint* joint = mjs_asJoint(mjs_firstChild(root, mjOBJ_JOINT, 0));
  if (joint == nullptr || joint->type != mjJNT_FREE) {
    set_error(world, "the robot's root body needs a <freejoint/>: ", robot.root_body);
    return YAPS_STATUS_BACKEND_FAILURE;
  }
  if (robot.asset_directory != nullptr) {
    anchor_directory(source->compiler.meshdir, robot.asset_directory);
    anchor_directory(source->compiler.texturedir, robot.asset_directory);
  }

  // The arena's solver options win. Without this, MuJoCo prints a warning for each one that differs.
  source->option = arena->option;
  source->authored = arena->authored;

  mjsFrame* frame = mjs_addFrame(mjs_findBody(arena, "world"), nullptr);
  const mjsElement* attached =
      mjs_attach(frame->element, root->element, robot.name_prefix, "");
  mjsBody* placed =
      mjs_findBody(arena, (std::string(robot.name_prefix) + robot.root_body).c_str());
  if (attached == nullptr || placed == nullptr) {
    const char* detail = mjs_getError(arena);
    set_error(world, "could not attach the robot to the arena: ",
              detail != nullptr ? detail : "no detail available");
    return YAPS_STATUS_BACKEND_FAILURE;
  }

  placed->pos[0] = robot.origin_x_m;
  placed->pos[1] = robot.origin_y_m;
  placed->pos[2] = robot.origin_z_m;
  placed->quat[0] = 1.0;
  placed->quat[1] = placed->quat[2] = placed->quat[3] = 0.0;
  mjs_defaultOrientation(&placed->alt);
  add_wheel_contacts(placed, robot);
  return YAPS_STATUS_OK;
}

#endif  // YAPS_WITH_MUJOCO

bool is_valid_middle_wheel_drop(const YapsRobotPlacement& robot) noexcept {
  return robot.middle_wheel_drop_m == YAPS_NO_MIDDLE_WHEELS ||
         (robot.middle_wheel_drop_m >= 0.0 && robot.middle_wheel_drop_m < robot.wheel_radius_m);
}

bool is_finite_placement(const YapsRobotPlacement& robot) noexcept {
  return std::isfinite(robot.origin_x_m) && std::isfinite(robot.origin_y_m) &&
         std::isfinite(robot.origin_z_m) && std::isfinite(robot.wheel_offset_x_m) &&
         std::isfinite(robot.wheel_offset_y_m) && std::isfinite(robot.wheel_center_z_m) &&
         std::isfinite(robot.wheel_radius_m) && std::isfinite(robot.middle_wheel_drop_m);
}

}  // namespace

extern "C" {

YAPS_API uint32_t yaps_abi_version(void) { return YAPS_ABI_VERSION; }

YAPS_API int32_t yaps_backend_is_mujoco_enabled(void) {
#if defined(YAPS_WITH_MUJOCO)
  return 1;
#else
  return 0;
#endif
}

YAPS_API YapsStatusCode yaps_world_create(const YapsWorldConfig* config, YapsWorld** out_world) {
  if (config == nullptr || out_world == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  *out_world = nullptr;

  if (!is_valid_config(*config)) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
  if (config->worker_threads > YAPS_MAX_WORKER_THREADS) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }

  auto world = std::unique_ptr<YapsWorld>(new (std::nothrow) YapsWorld{});
  if (!world) {
    return YAPS_STATUS_OUT_OF_MEMORY;
  }
  world->config = *config;
  *out_world = world.release();
  return YAPS_STATUS_OK;
}

YAPS_API YapsStatusCode yaps_world_load_mjcf(YapsWorld* world, const char* mjcf_xml) {
  if (world == nullptr || mjcf_xml == nullptr || mjcf_xml[0] == '\0') {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  clear_error(*world);
#if defined(YAPS_WITH_MUJOCO)
  const yaps::native::DeterministicFpuGuard fpu_guard;

  const SpecPtr spec = parse_mjcf(*world, mjcf_xml, "MJCF parse error: ");
  return spec ? install_spec(*world, spec.get()) : YAPS_STATUS_BACKEND_FAILURE;
#else
  return YAPS_STATUS_OK;
#endif
}

YAPS_API YapsStatusCode yaps_world_load_mjcf_with_robot_v2(
    YapsWorld* world, const char* arena_xml, const YapsRobotPlacement* robot) {
  if (world == nullptr || arena_xml == nullptr || arena_xml[0] == '\0' || robot == nullptr ||
      robot->mjcf_xml == nullptr || robot->mjcf_xml[0] == '\0' || robot->root_body == nullptr ||
      robot->root_body[0] == '\0' || robot->name_prefix == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  clear_error(*world);
  if (!is_finite_placement(*robot)) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
  if (robot->wheel_radius_m <= 0.0 || !is_valid_middle_wheel_drop(*robot)) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
#if defined(YAPS_WITH_MUJOCO)
  const yaps::native::DeterministicFpuGuard fpu_guard;
  // The arena refers to the robot's spec until it is compiled, so it must be destroyed first.
  const SpecPtr source = parse_mjcf(*world, robot->mjcf_xml, "robot MJCF parse error: ");
  if (!source) {
    return YAPS_STATUS_BACKEND_FAILURE;
  }
  const SpecPtr arena = parse_mjcf(*world, arena_xml, "arena MJCF parse error: ");
  if (!arena) {
    return YAPS_STATUS_BACKEND_FAILURE;
  }
  const YapsStatusCode status = attach_robot(*world, arena.get(), source.get(), *robot);
  return status == YAPS_STATUS_OK ? install_spec(*world, arena.get()) : status;
#else
  return YAPS_STATUS_OK;
#endif
}

YAPS_API YapsStatusCode yaps_world_model_info(const YapsWorld* world, YapsModelInfo* out_info) {
  if (world == nullptr || out_info == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  *out_info = YapsModelInfo{};
#if defined(YAPS_WITH_MUJOCO)
  if (world->model != nullptr) {
    out_info->body_count = dynamic_body_count(*world->model);
    out_info->joint_count = static_cast<uint32_t>(world->model->njnt);
    out_info->scalar_joint_count = world->scalar_joint_count;
    out_info->actuator_count = static_cast<uint32_t>(world->model->nu);
  }
#endif
  return YAPS_STATUS_OK;
}

YAPS_API const char* yaps_world_object_name(
    const YapsWorld* world, YapsObjectKind kind, uint32_t index) {
  const char* name = nullptr;
#if defined(YAPS_WITH_MUJOCO)
  // mj_id2name() returns null for an id that is out of range.
  if (world != nullptr && world->model != nullptr && index < static_cast<uint32_t>(INT32_MAX)) {
    const int id = static_cast<int>(index);
    switch (kind) {
      case YAPS_OBJECT_BODY:
        name = mj_id2name(world->model, mjOBJ_BODY, id + 1);
        break;
      case YAPS_OBJECT_JOINT:
        name = mj_id2name(world->model, mjOBJ_JOINT, id);
        break;
      case YAPS_OBJECT_ACTUATOR:
        name = mj_id2name(world->model, mjOBJ_ACTUATOR, id);
        break;
      case YAPS_OBJECT_GEOM:
        name = mj_id2name(world->model, mjOBJ_GEOM, id);
        break;
    }
  }
#else
  (void)world;
  (void)kind;
  (void)index;
#endif
  return name != nullptr ? name : "";
}

YAPS_API YapsStatusCode yaps_world_actuator_info(
    const YapsWorld* world, uint32_t actuator_id, YapsActuatorInfo* out_info) {
  if (world == nullptr || out_info == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  *out_info = YapsActuatorInfo{};
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr || actuator_id >= static_cast<uint32_t>(world->model->nactuator)) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const mjModel& model = *world->model;
  const std::size_t id = actuator_id;
  const int transmission = model.actuator_trntype[id];
  const bool on_joint = transmission == mjTRN_JOINT || transmission == mjTRN_JOINTINPARENT;
  out_info->joint_id = on_joint ? static_cast<uint32_t>(model.actuator_trnid[id * 2U]) : UINT32_MAX;
  const bool is_motor = model.actuator_dyntype[id] == mjDYN_NONE &&
                        model.actuator_gaintype[id] == mjGAIN_FIXED &&
                        model.actuator_gainprm[id * mjNGAIN] == 1.0 &&
                        model.actuator_biastype[id] == mjBIAS_NONE;
  out_info->is_motor = is_motor ? 1U : 0U;
  // Gears are stored per force output. An actuator on a slide or hinge joint has one.
  const int output = model.actuator_outadr[id];
  out_info->gear =
      output >= 0 ? model.actuator_gear[static_cast<std::size_t>(output) * 6U] : 0.0;
  return YAPS_STATUS_OK;
#else
  (void)actuator_id;
  return YAPS_STATUS_INVALID_ARGUMENT;
#endif
}

YAPS_API YapsStatusCode yaps_world_mass_properties(
    const YapsWorld* world, uint32_t body_index, YapsMassProperties* out_properties) {
  if (world == nullptr || out_properties == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  *out_properties = YapsMassProperties{};
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr || body_index >= dynamic_body_count(*world->model)) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const std::size_t body = body_index + 1U;
  const std::size_t base = body * 3U;
  out_properties->total_mass_kg = world->model->body_subtreemass[body];
  mjtNum from_origin[3];
  mju_sub3(from_origin, world->data->subtree_com + base, world->data->xpos + base);
  mju_mulMatTVec3(out_properties->total_center_m, world->data->xmat + body * 9U, from_origin);
  mju_copy3(out_properties->own_center_m, world->model->body_ipos + base);
#else
  (void)body_index;
#endif
  return YAPS_STATUS_OK;
}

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
    YapsOverlap* out_overlap) {
  if (world == nullptr || out_overlap == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  *out_overlap = YapsOverlap{-1, -1, 0.0};
  const std::array<double, 7> pose{pos_x_m, pos_y_m, pos_z_m, quat_w, quat_x, quat_y, quat_z};
  if (!std::all_of(pose.begin(), pose.end(), [](double v) { return std::isfinite(v); })) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr || world->data == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const int joint_id = find_free_joint(*world->model, body_index);
  if (joint_id < 0) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const yaps::native::DeterministicFpuGuard fpu_guard;
  double* qpos = world->data->qpos + world->model->jnt_qposadr[joint_id];
  std::array<double, 7> before{};
  std::copy_n(qpos, before.size(), before.begin());

  std::copy_n(pose.begin(), pose.size(), qpos);  // MuJoCo normalizes the quaternion itself.
  refresh_kinematics(*world);
  mj_collision(world->model, world->data);
  *out_overlap =
      deepest_field_contact(*world->model, *world->data, static_cast<int>(body_index) + 1);

  std::copy_n(before.begin(), before.size(), qpos);
  refresh_kinematics(*world);
  mj_collision(world->model, world->data);
#else
  (void)body_index;
#endif
  return YAPS_STATUS_OK;
}

YAPS_API void yaps_world_destroy(YapsWorld* world) {
  delete world;
}

YAPS_API YapsStatusCode yaps_world_set_body_wrench(
    YapsWorld* world,
    uint32_t body_index,
    double force_x_n,
    double force_y_n,
    double force_z_n,
    double torque_x_nm,
    double torque_y_nm,
    double torque_z_nm) {
  if (world == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  if (!std::isfinite(force_x_n) || !std::isfinite(force_y_n) || !std::isfinite(force_z_n) ||
      !std::isfinite(torque_x_nm) || !std::isfinite(torque_y_nm) || !std::isfinite(torque_z_nm)) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr || world->data == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const int body_id = static_cast<int>(body_index) + 1;
  if (body_id < 1 || body_id >= world->model->nbody) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const std::size_t base = static_cast<std::size_t>(body_id) * 6U;
  world->data->xfrc_applied[base + 0U] = force_x_n;
  world->data->xfrc_applied[base + 1U] = force_y_n;
  world->data->xfrc_applied[base + 2U] = force_z_n;
  world->data->xfrc_applied[base + 3U] = torque_x_nm;
  world->data->xfrc_applied[base + 4U] = torque_y_nm;
  world->data->xfrc_applied[base + 5U] = torque_z_nm;
#else
  (void)body_index;
#endif
  return YAPS_STATUS_OK;
}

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
    uint8_t zero_velocity) {
  if (world == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  if (!std::isfinite(pos_x_m) || !std::isfinite(pos_y_m) || !std::isfinite(pos_z_m) ||
      !std::isfinite(quat_w) || !std::isfinite(quat_x) || !std::isfinite(quat_y) ||
      !std::isfinite(quat_z)) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
  const yaps::native::DeterministicFpuGuard fpu_guard;
  const double qnorm =
      std::sqrt(quat_w * quat_w + quat_x * quat_x + quat_y * quat_y + quat_z * quat_z);
  if (!std::isfinite(qnorm) || qnorm <= 1e-9) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const double inv = 1.0 / qnorm;
  const double qw_n = quat_w * inv;
  const double qx_n = quat_x * inv;
  const double qy_n = quat_y * inv;
  const double qz_n = quat_z * inv;
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr || world->data == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const int jnt_id = find_free_joint(*world->model, body_index);
  if (jnt_id < 0) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const int qadr = world->model->jnt_qposadr[jnt_id];
  world->data->qpos[qadr + 0] = pos_x_m;
  world->data->qpos[qadr + 1] = pos_y_m;
  world->data->qpos[qadr + 2] = pos_z_m;
  world->data->qpos[qadr + 3] = qw_n;
  world->data->qpos[qadr + 4] = qx_n;
  world->data->qpos[qadr + 5] = qy_n;
  world->data->qpos[qadr + 6] = qz_n;
  if (zero_velocity != 0U) {
    const int dadr = world->model->jnt_dofadr[jnt_id];
    std::fill_n(world->data->qvel + dadr, 6, 0.0);
  }
  world->kinematics_dirty = true;
#else
  (void)body_index;
  (void)zero_velocity;
  (void)qw_n;
  (void)qx_n;
  (void)qy_n;
  (void)qz_n;
#endif
  return YAPS_STATUS_OK;
}

YAPS_API YapsStatusCode yaps_world_set_body_velocity(
    YapsWorld* world,
    uint32_t body_index,
    double vx_mps,
    double vy_mps,
    double vz_mps,
    double wx_rps,
    double wy_rps,
    double wz_rps) {
  if (world == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  if (!std::isfinite(vx_mps) || !std::isfinite(vy_mps) || !std::isfinite(vz_mps) ||
      !std::isfinite(wx_rps) || !std::isfinite(wy_rps) || !std::isfinite(wz_rps)) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr || world->data == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const int jnt_id = find_free_joint(*world->model, body_index);
  if (jnt_id < 0) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const yaps::native::DeterministicFpuGuard fpu_guard;

  // A free joint stores linear velocity in world axes but angular velocity in body axes.
  const mjtNum* qpos_quat = world->data->qpos + world->model->jnt_qposadr[jnt_id] + 3;
  mjtNum world_to_body[4] = {qpos_quat[0], qpos_quat[1], qpos_quat[2], qpos_quat[3]};
  mju_normalize4(world_to_body);
  mju_negQuat(world_to_body, world_to_body);
  const mjtNum world_spin[3] = {wx_rps, wy_rps, wz_rps};

  mjtNum* qvel = world->data->qvel + world->model->jnt_dofadr[jnt_id];
  qvel[0] = vx_mps;
  qvel[1] = vy_mps;
  qvel[2] = vz_mps;
  mju_rotVecQuat(qvel + 3, world_spin, world_to_body);
  world->kinematics_dirty = true;
#else
  (void)body_index;
#endif
  return YAPS_STATUS_OK;
}

YAPS_API YapsStatusCode yaps_world_set_ball_lift(
    YapsWorld* world, uint32_t body_index, double max_lift_coefficient, double lift_slope) {
  if (world == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  clear_error(*world);
  if (!std::isfinite(max_lift_coefficient) || !std::isfinite(lift_slope)) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
  if (max_lift_coefficient < 0.0 || lift_slope <= 0.0) {
    set_error(*world, "a lift coefficient below 0, or a lift slope that is not above 0", "");
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  mjModel& model = *world->model;
  if (const char* problem = find_ball_problem(model, body_index); problem != nullptr) {
    set_error(*world, problem, "");
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const std::size_t body = body_index + 1U;
  const auto geom = static_cast<std::size_t>(model.body_geomadr[body]);
  const auto dof = static_cast<std::size_t>(model.jnt_dofadr[model.body_jntadr[body]]);
  const BallLift lift{body, dof, model.geom_size[geom * 3U], max_lift_coefficient, lift_slope};
  std::vector<BallLift>& balls = world->ball_lifts;
  const auto existing = std::find_if(
      balls.begin(), balls.end(), [body](const BallLift& ball) { return ball.body == body; });
  if (existing != balls.end()) {
    *existing = lift;
  } else {
    try {
      balls.push_back(lift);
    } catch (const std::bad_alloc&) {
      return YAPS_STATUS_OUT_OF_MEMORY;
    }
    // The air that moves with the ball. It resists acceleration, but it has no weight.
    const double added_mass =
        0.5 * model.opt.density * (4.0 / 3.0) * mjPI * lift.radius_m * lift.radius_m * lift.radius_m;
    for (std::size_t axis = 0; axis < 3U; ++axis) {
      model.dof_armature[dof + axis] += added_mass;
      // MuJoCo reads the inertia of a body without children from here instead.
      model.dof_M0[dof + axis] += added_mass;
    }
  }
  mjtNum* fluid = model.geom_fluid + geom * mjNFLUID;
  fluid[FLUID_MAGNUS] = 0.0;
  mju_zero3(fluid + FLUID_ADDED_MASS);
#else
  (void)body_index;
#endif
  return YAPS_STATUS_OK;
}

YAPS_API YapsStatusCode yaps_world_read_fluid_coefficients(
    const YapsWorld* world, uint32_t body_index, double* out_values) {
  if (world == nullptr || out_values == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr || body_index >= dynamic_body_count(*world->model) ||
      world->model->body_geomnum[body_index + 1U] < 1) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const auto geom = static_cast<std::size_t>(world->model->body_geomadr[body_index + 1U]);
  std::copy_n(world->model->geom_fluid + geom * mjNFLUID, YAPS_FLUID_VALUES, out_values);
  return YAPS_STATUS_OK;
#else
  (void)body_index;
  return YAPS_STATUS_INVALID_ARGUMENT;
#endif
}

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
    YapsStepStats* out_stats) {
  if (world == nullptr || out_body_count == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->diverged) {
    *out_body_count = 0;
    set_error(*world, "world is unusable after an earlier solver divergence",
              "; reload the MJCF to recover");
    return YAPS_STATUS_SOLVER_DIVERGED;
  }
#endif
  clear_error(*world);
  if (!std::isfinite(step_seconds) || step_seconds <= 0.0) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
  if (step_seconds > MAX_STEP_SECONDS) {
    set_error(*world, "step_seconds is longer than 10 seconds", "");
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  if (command_count > 0 && commands == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  uint32_t command_capacity = world->config.max_actuators;
#if defined(YAPS_WITH_MUJOCO)
  if (world->model != nullptr) {
    command_capacity = std::max(command_capacity, static_cast<uint32_t>(world->model->nu));
  }
#endif
  if (command_count > command_capacity) {
    set_error(*world, "actuator command count exceeds max_actuators", "");
    return YAPS_STATUS_CAPACITY_EXCEEDED;
  }
  if (body_capacity > 0 && out_body_states == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }

  for (uint32_t i = 0; i < command_count; ++i) {
    if (!std::isfinite(commands[i].command_value) ||
        !std::isfinite(commands[i].bus_voltage_volts)) {
      return YAPS_STATUS_NON_FINITE_INPUT;
    }
  }

  const yaps::native::DeterministicFpuGuard fpu_guard;

  const auto substeps = static_cast<uint64_t>(
      std::llround(step_seconds / world->config.substep_seconds));
  const uint64_t effective_substeps = substeps > 0 ? substeps : 1;

#if defined(YAPS_WITH_MUJOCO)
  if (world->model != nullptr && world->data != nullptr) {
    if (!fits_body_capacity(*world, body_capacity) ||
        (out_joint_states != nullptr && !fits_joint_capacity(*world, joint_capacity))) {
      *out_body_count = 0;
      return YAPS_STATUS_CAPACITY_EXCEEDED;
    }

    // Setpoints go straight to data->ctrl: the MJCF actuator type gives them their meaning, so
    // control_mode is deliberately neither interpreted nor rejected.
    for (uint32_t i = 0; i < command_count; ++i) {
      const int actuator_idx = static_cast<int>(commands[i].actuator_id);
      if (actuator_idx >= 0 && actuator_idx < world->model->nu) {
        world->data->ctrl[actuator_idx] = commands[i].command_value;
      }
    }

    for (uint64_t s = 0; s < effective_substeps; ++s) {
      // The only place that clears it. Every force below adds to it.
      mju_zero(world->data->qfrc_applied, static_cast<int>(world->model->nv));
      if (world->ball_lifts.empty()) {
        mj_step(world->model, world->data);
      } else {
        mj_step1(world->model, world->data);
        apply_ball_lift(*world->model, *world->data, world->ball_lifts);
        mj_step2(world->model, world->data);
      }
      world->total_substeps += 1;
      // Check every substep: by default MuJoCo resets the world on a bad state and carries on.
      if (latch_divergence(*world)) {
        *out_body_count = 0;
        return YAPS_STATUS_SOLVER_DIVERGED;
      }
    }
    // mj_step checks qpos and qvel only on entry, so check what the last substep integrated.
    mj_checkPos(world->model, world->data);
    mj_checkVel(world->model, world->data);
    if (latch_divergence(*world)) {
      *out_body_count = 0;
      return YAPS_STATUS_SOLVER_DIVERGED;
    }
    world->simulated_time_seconds = world->data->time;

    // mj_step integrates last, which leaves xpos, xquat and cvel one substep behind data->time.
    refresh_kinematics(*world);
    *out_body_count = write_body_states(*world, out_body_states);
    if (out_joint_states != nullptr) {
      write_joint_states(*world, out_joint_states);
    }
    if (out_stats != nullptr) {
      out_stats->total_substeps_executed = world->total_substeps;
      out_stats->simulated_time_seconds = world->simulated_time_seconds;
      out_stats->active_contact_count = static_cast<uint32_t>(world->data->ncon);
      out_stats->solver_iterations_used = max_solver_iterations(*world->data);
      out_stats->contact_buffer_full_warnings =
          static_cast<uint32_t>(world->data->warning[mjWARN_CONTACTFULL].number);
      out_stats->constraint_buffer_full_warnings =
          static_cast<uint32_t>(world->data->warning[mjWARN_CNSTRFULL].number);
    }
    return YAPS_STATUS_OK;
  }
#endif

  (void)out_joint_states;
  (void)joint_capacity;
  for (uint64_t s = 0; s < effective_substeps; ++s) {
    world->total_substeps += 1;
    world->simulated_time_seconds += world->config.substep_seconds;
  }

  *out_body_count = 0;
  if (out_stats != nullptr) {
    out_stats->total_substeps_executed = world->total_substeps;
    out_stats->simulated_time_seconds = world->simulated_time_seconds;
    out_stats->active_contact_count = 0;
    out_stats->solver_iterations_used = 0;
    out_stats->contact_buffer_full_warnings = 0;
    out_stats->constraint_buffer_full_warnings = 0;
  }
  return YAPS_STATUS_OK;
}

YAPS_API YapsStatusCode yaps_world_read_body_states(
    YapsWorld* world,
    YapsBodyState* out_body_states,
    uint32_t body_capacity,
    uint32_t* out_body_count) {
  if (world == nullptr || out_body_count == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  *out_body_count = 0;
  if (body_capacity > 0 && out_body_states == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->diverged) {
    set_error(*world, "world is unusable after an earlier solver divergence",
              "; reload the MJCF to recover");
    return YAPS_STATUS_SOLVER_DIVERGED;
  }
  clear_error(*world);
  if (world->model != nullptr && world->data != nullptr) {
    if (!fits_body_capacity(*world, body_capacity)) {
      return YAPS_STATUS_CAPACITY_EXCEEDED;
    }
    const yaps::native::DeterministicFpuGuard fpu_guard;
    if (world->kinematics_dirty) {
      refresh_kinematics(*world);
    }
    *out_body_count = write_body_states(*world, out_body_states);
  }
#endif
  return YAPS_STATUS_OK;
}

YAPS_API YapsStatusCode yaps_world_read_joint_states(
    YapsWorld* world,
    YapsJointState* out_joint_states,
    uint32_t joint_capacity,
    uint32_t* out_joint_count) {
  if (world == nullptr || out_joint_count == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  *out_joint_count = 0;
  if (joint_capacity > 0 && out_joint_states == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->diverged) {
    set_error(*world, "world is unusable after an earlier solver divergence",
              "; reload the MJCF to recover");
    return YAPS_STATUS_SOLVER_DIVERGED;
  }
  clear_error(*world);
  if (world->model != nullptr && world->data != nullptr) {
    if (!fits_joint_capacity(*world, joint_capacity)) {
      return YAPS_STATUS_CAPACITY_EXCEEDED;
    }
    write_joint_states(*world, out_joint_states);
    *out_joint_count = world->scalar_joint_count;
  }
#endif
  return YAPS_STATUS_OK;
}

YAPS_API YapsStatusCode yaps_raycast_batch(
    YapsWorld* world,
    const YapsRaycastRequest* requests,
    uint32_t ray_count,
    YapsRaycastHit* out_hits) {
  if (world == nullptr || (ray_count > 0 && (requests == nullptr || out_hits == nullptr))) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->diverged) {
    set_error(*world, "world is unusable after an earlier solver divergence",
              "; reload the MJCF to recover");
    return YAPS_STATUS_SOLVER_DIVERGED;
  }
#endif
  clear_error(*world);
  for (uint32_t i = 0; i < ray_count; ++i) {
    const YapsStatusCode status = check_ray(*world, requests[i], i);
    if (status != YAPS_STATUS_OK) {
      return status;
    }
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->model != nullptr && world->data != nullptr) {
    for (uint32_t i = 0; i < ray_count; ++i) {
      const int body_id = requests[i].exclude_body_id;
      if (body_id < -1 || body_id >= world->model->nbody) {
        set_error(*world, "ray ", "");
        append_error(*world, uint64_t{i});
        append_error(*world, " excludes a body that does not exist");
        return YAPS_STATUS_INVALID_ARGUMENT;
      }
    }
    const yaps::native::DeterministicFpuGuard fpu_guard;
    if (world->kinematics_dirty) {
      refresh_kinematics(*world);
    }
    // Not mj_multiRay for rays with a common origin: it finds the same hits, but prepares every geom
    // of the model first, and was slower in all sizes measured (1 to 64 rays, 31 to 431 geoms).
    for (uint32_t i = 0; i < ray_count; ++i) {
      out_hits[i] = cast_ray(*world->model, *world->data, requests[i]);
    }
    return YAPS_STATUS_OK;
  }
#endif
  std::fill_n(out_hits, ray_count, RAYCAST_MISS);
  return YAPS_STATUS_OK;
}

YAPS_API const char* yaps_world_last_error(const YapsWorld* world) {
  return world != nullptr ? world->last_error : "";
}

}  // extern "C"
