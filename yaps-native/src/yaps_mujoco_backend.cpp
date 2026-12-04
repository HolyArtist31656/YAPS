// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yaps/yaps_physics_abi.h"

#include <cmath>
#include <cstdint>
#include <memory>
#include <new>

#include "yaps_fpu_guard.hpp"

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
};

extern "C" {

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

YAPS_API void yaps_world_destroy(YapsWorld* world) {
  delete world;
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

  // Validate all incoming actuator values fail-closed before touching solver state.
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

  // Phase 1 hooks MuJoCo 4.1.0 mj_step() inside this fixed-substep loop.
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
