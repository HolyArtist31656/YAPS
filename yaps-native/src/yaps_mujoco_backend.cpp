// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yaps/yaps_physics_abi.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <thread>

#include "yaps_fpu_guard.hpp"

#if defined(YAPS_WITH_MUJOCO)
#include <mujoco/mujoco.h>
#endif

namespace {

constexpr double MIN_SUBSTEP_SECONDS = 1e-5;
constexpr double MAX_SUBSTEP_SECONDS = 0.02;

// NativePhysicsBridge.java mirrors these layouts by byte offset.
static_assert(sizeof(YapsWorldConfig) == 40U && offsetof(YapsWorldConfig, worker_threads) == 32U);
static_assert(sizeof(YapsActuatorCommand) == 24U);
static_assert(sizeof(YapsBodyState) == 112U);
static_assert(sizeof(YapsStepStats) == 32U &&
              offsetof(YapsStepStats, contact_buffer_full_warnings) == 24U);

bool is_valid_config(const YapsWorldConfig& config) noexcept {
  return std::isfinite(config.gravity_z_meters_per_sec_sq) &&
         std::isfinite(config.substep_seconds) &&
         config.substep_seconds >= MIN_SUBSTEP_SECONDS &&
         config.substep_seconds <= MAX_SUBSTEP_SECONDS &&
         config.max_bodies > 0;
}

}  // namespace

struct YapsWorld {
  YapsWorldConfig config{};
  uint64_t total_substeps{0};
  double simulated_time_seconds{0.0};
#if defined(YAPS_WITH_MUJOCO)
  mjModel* model{nullptr};
  mjData* data{nullptr};
  /** Set when MuJoCo reports a bad state; only a successful MJCF load clears it. */
  bool diverged{false};
  /** True when qpos or qvel changed after the derived body kinematics were last computed. */
  bool kinematics_dirty{false};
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

#if defined(YAPS_WITH_MUJOCO)

void append_error(YapsWorld& world, uint64_t value) noexcept {
  char digits[24] = {};  // A uint64_t has at most 20 decimal digits.
  std::to_chars(digits, digits + sizeof(digits) - 1U, value);
  append_error(world, digits);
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

#endif  // YAPS_WITH_MUJOCO

}  // namespace

extern "C" {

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

  char error_buffer[YAPS_LAST_ERROR_CAPACITY] = {};
  mjSpec* spec = mj_parseXMLString(mjcf_xml, nullptr, error_buffer, sizeof(error_buffer));
  if (spec == nullptr) {
    set_error(*world, "MJCF parse error: ", error_buffer);
    return YAPS_STATUS_BACKEND_FAILURE;
  }

  mjModel* compiled_model = mj_compile(spec, nullptr);
  if (compiled_model == nullptr) {
    // The message belongs to the spec, so copy it before deleting the spec.
    const char* compile_error = mjs_getError(spec);
    set_error(*world, "MJCF compile error: ",
              compile_error != nullptr ? compile_error : "no detail available");
    mj_deleteSpec(spec);
    return YAPS_STATUS_BACKEND_FAILURE;
  }
  mj_deleteSpec(spec);

  compiled_model->opt.timestep = world->config.substep_seconds;
  compiled_model->opt.gravity[0] = 0.0;
  compiled_model->opt.gravity[1] = 0.0;
  compiled_model->opt.gravity[2] = world->config.gravity_z_meters_per_sec_sq;

  mjData* compiled_data = mj_makeData(compiled_model);
  if (compiled_data == nullptr) {
    mj_deleteModel(compiled_model);
    set_error(*world, "mj_makeData could not allocate the simulation state", "");
    return YAPS_STATUS_OUT_OF_MEMORY;
  }

  const int worker_threads =
      resolve_worker_threads(world->config.worker_threads, static_cast<int>(compiled_model->nbody));
  if (worker_threads > 1) {
    mju_threadpool(compiled_data, worker_threads);
  }
  mj_forward(compiled_model, compiled_data);

  if (world->data != nullptr) {
    mju_threadpool(world->data, 0);
    mj_deleteData(world->data);
  }
  if (world->model != nullptr) {
    mj_deleteModel(world->model);
  }
  world->model = compiled_model;
  world->data = compiled_data;
  world->diverged = false;
  world->kinematics_dirty = false;
  world->total_substeps = 0;
  world->simulated_time_seconds = 0.0;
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

YAPS_API YapsStatusCode yaps_world_step(
    YapsWorld* world,
    double step_seconds,
    const YapsActuatorCommand* commands,
    uint32_t command_count,
    YapsBodyState* out_body_states,
    uint32_t body_capacity,
    uint32_t* out_body_count,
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
  if (command_count > 0 && commands == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  if (command_count > world->config.max_actuators) {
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
    if (!fits_body_capacity(*world, body_capacity)) {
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
      mj_step(world->model, world->data);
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

YAPS_API const char* yaps_world_last_error(const YapsWorld* world) {
  return world != nullptr ? world->last_error : "";
}

}  // extern "C"
