// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yaps/yaps_physics_abi.h"

#include <algorithm>
#include <cmath>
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
  mjThreadPool* thread_pool{nullptr};
#endif

  ~YapsWorld() {
#if defined(YAPS_WITH_MUJOCO)
    if (data != nullptr) {
      mj_deleteData(data);
      data = nullptr;
    }
    if (thread_pool != nullptr) {
      mju_threadPoolDestroy(thread_pool);
      thread_pool = nullptr;
    }
    if (model != nullptr) {
      mj_deleteModel(model);
      model = nullptr;
    }
#endif
  }
};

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
#if defined(YAPS_WITH_MUJOCO)
  char error_buffer[1024] = {0};
  mjSpec* spec = mj_parseXMLString(mjcf_xml, nullptr, error_buffer, sizeof(error_buffer));
  if (spec == nullptr) {
    return YAPS_STATUS_BACKEND_FAILURE;
  }

  mjModel* compiled_model = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  if (compiled_model == nullptr) {
    return YAPS_STATUS_BACKEND_FAILURE;
  }

  compiled_model->opt.timestep = world->config.substep_seconds;
  compiled_model->opt.gravity[0] = 0.0;
  compiled_model->opt.gravity[1] = 0.0;
  compiled_model->opt.gravity[2] = world->config.gravity_z_meters_per_sec_sq;

  mjData* compiled_data = mj_makeData(compiled_model);
  if (compiled_data == nullptr) {
    mj_deleteModel(compiled_model);
    return YAPS_STATUS_OUT_OF_MEMORY;
  }

  mjThreadPool* compiled_pool = nullptr;
  if (compiled_model->nbody > 16) {
    const unsigned int hw = std::thread::hardware_concurrency();
    const int num_threads = std::clamp(static_cast<int>(hw / 2U), 1, 8);
    if (num_threads > 1) {
      compiled_pool = mju_threadPoolCreate(static_cast<std::size_t>(num_threads));
      if (compiled_pool != nullptr) {
        mju_bindThreadPool(compiled_data, compiled_pool);
      }
    }
  }

  mj_forward(compiled_model, compiled_data);

  if (world->data != nullptr) {
    mj_deleteData(world->data);
  }
  if (world->thread_pool != nullptr) {
    mju_threadPoolDestroy(world->thread_pool);
  }
  if (world->model != nullptr) {
    mj_deleteModel(world->model);
  }
  world->model = compiled_model;
  world->data = compiled_data;
  world->thread_pool = compiled_pool;
  world->total_substeps = 0;
  world->simulated_time_seconds = 0.0;
  return YAPS_STATUS_OK;
#else
  return YAPS_STATUS_OK;
#endif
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
  const int body_id = static_cast<int>(body_index) + 1;
  if (body_id < 1 || body_id >= world->model->nbody || world->model->body_jntnum[body_id] < 1) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const int jnt_id = world->model->body_jntadr[body_id];
  if (jnt_id < 0 || jnt_id >= world->model->njnt ||
      world->model->jnt_type[jnt_id] != mjJNT_FREE) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  const int qadr = world->model->jnt_qposadr[jnt_id];
  if (qadr < 0 || (qadr + 6) >= world->model->nq) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  world->data->qpos[qadr + 0] = pos_x_m;
  world->data->qpos[qadr + 1] = pos_y_m;
  world->data->qpos[qadr + 2] = pos_z_m;
  world->data->qpos[qadr + 3] = qw_n;
  world->data->qpos[qadr + 4] = qx_n;
  world->data->qpos[qadr + 5] = qy_n;
  world->data->qpos[qadr + 6] = qz_n;
  if (zero_velocity != 0U) {
    const int dadr = world->model->jnt_dofadr[jnt_id];
    if (dadr >= 0 && (dadr + 5) < world->model->nv) {
      for (int i = 0; i < 6; ++i) {
        world->data->qvel[dadr + i] = 0.0;
      }
    }
  }
  mj_forward(world->model, world->data);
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
    YapsWorld* world, uint32_t body_index,
    double vx, double vy, double vz, double wx, double wy, double wz) {
  if (world == nullptr) return YAPS_STATUS_INVALID_ARGUMENT;
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(vz) ||
      !std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz)) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
#if defined(YAPS_WITH_MUJOCO)
  if (world->model == nullptr || world->data == nullptr) return YAPS_STATUS_INVALID_ARGUMENT;
  const int bid = static_cast<int>(body_index) + 1;
  if (bid < 1 || bid >= world->model->nbody || world->model->body_jntnum[bid] < 1) return YAPS_STATUS_INVALID_ARGUMENT;
  const int jid = world->model->body_jntadr[bid];
  if (jid < 0 || jid >= world->model->njnt || world->model->jnt_type[jid] != mjJNT_FREE) return YAPS_STATUS_INVALID_ARGUMENT;
  const int d = world->model->jnt_dofadr[jid];
  if (d < 0 || (d + 5) >= world->model->nv) return YAPS_STATUS_INVALID_ARGUMENT;
  world->data->qvel[d]=vx; world->data->qvel[d+1]=vy; world->data->qvel[d+2]=vz;
  world->data->qvel[d+3]=wx; world->data->qvel[d+4]=wy; world->data->qvel[d+5]=wz;
  mj_forward(world->model, world->data);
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
  if (!std::isfinite(step_seconds) || step_seconds <= 0.0) {
    return YAPS_STATUS_NON_FINITE_INPUT;
  }
  if (command_count > 0 && commands == nullptr) {
    return YAPS_STATUS_INVALID_ARGUMENT;
  }
  if (command_count > world->config.max_actuators) {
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

  yaps::native::DeterministicFpuGuard fpu_guard;

  const auto substeps = static_cast<uint64_t>(
      std::llround(step_seconds / world->config.substep_seconds));
  const uint64_t effective_substeps = substeps > 0 ? substeps : 1;

#if defined(YAPS_WITH_MUJOCO)
  if (world->model != nullptr && world->data != nullptr) {
    for (uint32_t i = 0; i < command_count; ++i) {
      const int actuator_idx = static_cast<int>(commands[i].actuator_id);
      if (actuator_idx >= 0 && actuator_idx < world->model->nu) {
        world->data->ctrl[actuator_idx] = commands[i].command_value;
      }
    }

    for (uint64_t s = 0; s < effective_substeps; ++s) {
      mj_step(world->model, world->data);
      world->total_substeps += 1;
    }
    world->simulated_time_seconds = world->data->time;

    const uint32_t dynamic_bodies =
        world->model->nbody > 1 ? static_cast<uint32_t>(world->model->nbody - 1) : 0U;
    const uint32_t write_count = dynamic_bodies < body_capacity ? dynamic_bodies : body_capacity;

    for (uint32_t idx = 0; idx < write_count; ++idx) {
      const int body_id = static_cast<int>(idx + 1U);
      mjtNum vel6[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      mj_objectVelocity(world->model, world->data, mjOBJ_BODY, body_id, vel6, 0);

      YapsBodyState& dst = out_body_states[idx];
      dst.body_id = static_cast<uint32_t>(body_id);
      dst.contact_flags = world->data->ncon > 0 ? 1U : 0U;
      dst.position_x_meters = world->data->xpos[3 * body_id + 0];
      dst.position_y_meters = world->data->xpos[3 * body_id + 1];
      dst.position_z_meters = world->data->xpos[3 * body_id + 2];
      dst.quaternion_w = world->data->xquat[4 * body_id + 0];
      dst.quaternion_x = world->data->xquat[4 * body_id + 1];
      dst.quaternion_y = world->data->xquat[4 * body_id + 2];
      dst.quaternion_z = world->data->xquat[4 * body_id + 3];
      dst.angular_velocity_x_rps = vel6[0];
      dst.angular_velocity_y_rps = vel6[1];
      dst.angular_velocity_z_rps = vel6[2];
      dst.linear_velocity_x_mps = vel6[3];
      dst.linear_velocity_y_mps = vel6[4];
      dst.linear_velocity_z_mps = vel6[5];
    }

    *out_body_count = write_count;
    if (out_stats != nullptr) {
      out_stats->total_substeps_executed = world->total_substeps;
      out_stats->simulated_time_seconds = world->simulated_time_seconds;
      out_stats->active_contact_count = static_cast<uint32_t>(world->data->ncon);
      out_stats->solver_iterations_used = static_cast<uint32_t>(world->data->solver_niter[0]);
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
  }
  return YAPS_STATUS_OK;
}

}  // extern "C"
