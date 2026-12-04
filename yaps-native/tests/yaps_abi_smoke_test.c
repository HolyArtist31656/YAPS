// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yaps/yaps_physics_abi.h"

#include <math.h>
#include <stdio.h>

#define YAPS_REQUIRE(condition)                                                  \
  do {                                                                           \
    if (!(condition)) {                                                          \
      fprintf(stderr, "FAIL: %s (%s:%d)\n", #condition, __FILE__, __LINE__);    \
      return 1;                                                                  \
    }                                                                            \
  } while (0)

int main(void) {
  YapsWorldConfig config = {
      .gravity_z_meters_per_sec_sq = -9.80665,
      .substep_seconds = 0.001,
      .deterministic_seed = 42ULL,
      .max_bodies = 128U,
      .max_actuators = 64U
  };

  YapsWorld* world = NULL;
  YAPS_REQUIRE(yaps_world_create(&config, &world) == YAPS_STATUS_OK);
  YAPS_REQUIRE(world != NULL);

  /* Verify fail-closed rejection of NaN actuator input. */
  YapsActuatorCommand bad_cmd = {
      .actuator_id = 0U,
      .control_mode = 0U,
      .command_value = NAN,
      .bus_voltage_volts = 12.0
  };
  YapsBodyState states[4];
  uint32_t body_count = 99U;
  YapsStepStats stats;
  YAPS_REQUIRE(
      yaps_world_step(world, 0.02, &bad_cmd, 1U, states, 4U, &body_count, &stats) ==
      YAPS_STATUS_NON_FINITE_INPUT);

  /* Verify nominal 20 ms WPILib loop advances exactly 20 x 1 ms substeps. */
  YapsActuatorCommand good_cmd = {
      .actuator_id = 0U,
      .control_mode = 0U,
      .command_value = 6.0,
      .bus_voltage_volts = 12.4
  };
  YAPS_REQUIRE(
      yaps_world_step(world, 0.02, &good_cmd, 1U, states, 4U, &body_count, &stats) ==
      YAPS_STATUS_OK);
  YAPS_REQUIRE(body_count == 0U);
  YAPS_REQUIRE(stats.total_substeps_executed == 20ULL);
  YAPS_REQUIRE(fabs(stats.simulated_time_seconds - 0.02) < 1e-12);

  yaps_world_destroy(world);
  printf("yaps_abi_smoke_test: PASS (20 substeps @ 1 kHz, fail-closed NaN verified)\n");
  return 0;
}
