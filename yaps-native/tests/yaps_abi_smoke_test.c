// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

#include "yaps/yaps_physics_abi.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define YAPS_REQUIRE(condition)                                                  \
  do {                                                                           \
    if (!(condition)) {                                                          \
      fprintf(stderr, "FAIL: %s (%s:%d)\n", #condition, __FILE__, __LINE__);    \
      return 1;                                                                  \
    }                                                                            \
  } while (0)

static const char TWO_FREE_SPHERES_MJCF[] =
    "<mujoco><worldbody>"
    "<body name='a' pos='0 0 5'><freejoint/><geom type='sphere' size='0.1' mass='1'/></body>"
    "<body name='b' pos='3 0 5'><freejoint/><geom type='sphere' size='0.1' mass='1'/></body>"
    "</worldbody></mujoco>";

/* NativePhysicsBridge.java addresses these structs by byte offset, so layout is part of the ABI. */
static int check_struct_layouts(void) {
  YAPS_REQUIRE(yaps_abi_version() == YAPS_ABI_VERSION);
  YAPS_REQUIRE(sizeof(YapsWorldConfig) == 40U);
  YAPS_REQUIRE(offsetof(YapsWorldConfig, max_actuators) == 28U);
  YAPS_REQUIRE(offsetof(YapsWorldConfig, worker_threads) == 32U);
  YAPS_REQUIRE(sizeof(YapsActuatorCommand) == 24U);
  YAPS_REQUIRE(sizeof(YapsBodyState) == 112U);
  YAPS_REQUIRE(offsetof(YapsBodyState, angular_velocity_z_rps) == 104U);
  YAPS_REQUIRE(sizeof(YapsJointState) == 24U);
  YAPS_REQUIRE(offsetof(YapsJointState, position) == 8U);
  YAPS_REQUIRE(sizeof(YapsModelInfo) == 16U);
  YAPS_REQUIRE(offsetof(YapsModelInfo, actuator_count) == 12U);
  YAPS_REQUIRE(sizeof(YapsActuatorInfo) == 16U);
  YAPS_REQUIRE(offsetof(YapsActuatorInfo, gear) == 8U);
  YAPS_REQUIRE(sizeof(YapsRobotPlacement) == 96U);
  YAPS_REQUIRE(offsetof(YapsRobotPlacement, wheel_radius_m) == 80U);
  YAPS_REQUIRE(offsetof(YapsRobotPlacement, middle_wheel_drop_m) == 88U);
  YAPS_REQUIRE(sizeof(YapsStepStats) == 32U);
  YAPS_REQUIRE(offsetof(YapsStepStats, solver_iterations_used) == 20U);
  YAPS_REQUIRE(offsetof(YapsStepStats, contact_buffer_full_warnings) == 24U);
  YAPS_REQUIRE(offsetof(YapsStepStats, constraint_buffer_full_warnings) == 28U);
  YAPS_REQUIRE(sizeof(YapsMassProperties) == 56U);
  YAPS_REQUIRE(offsetof(YapsMassProperties, own_center_m) == 32U);
  YAPS_REQUIRE(sizeof(YapsOverlap) == 16U);
  YAPS_REQUIRE(offsetof(YapsOverlap, depth_m) == 8U);
  YAPS_REQUIRE(sizeof(YapsRaycastRequest) == 64U);
  YAPS_REQUIRE(offsetof(YapsRaycastRequest, direction) == 24U);
  YAPS_REQUIRE(offsetof(YapsRaycastRequest, max_distance_m) == 48U);
  YAPS_REQUIRE(offsetof(YapsRaycastRequest, exclude_body_id) == 56U);
  YAPS_REQUIRE(offsetof(YapsRaycastRequest, flags) == 60U);
  YAPS_REQUIRE(sizeof(YapsRaycastHit) == 40U);
  YAPS_REQUIRE(offsetof(YapsRaycastHit, normal) == 8U);
  YAPS_REQUIRE(offsetof(YapsRaycastHit, hit_geom_id) == 32U);
  YAPS_REQUIRE(offsetof(YapsRaycastHit, hit_body_id) == 36U);
  YAPS_REQUIRE(sizeof(YapsStatusCode) == 4U);
  YAPS_REQUIRE(sizeof(YapsObjectKind) == 4U);
  YAPS_REQUIRE(YAPS_STATUS_CAPACITY_EXCEEDED == 5);
  YAPS_REQUIRE(YAPS_STATUS_SOLVER_DIVERGED == 6);
  return 0;
}

static int check_world_config_and_command_limits(YapsWorldConfig config) {
  YapsWorld* world = NULL;
  config.worker_threads = YAPS_MAX_WORKER_THREADS + 1U;
  YAPS_REQUIRE(yaps_world_create(&config, &world) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(world == NULL);

  config.worker_threads = 2U;
  config.max_actuators = 1U;
  YAPS_REQUIRE(yaps_world_create(&config, &world) == YAPS_STATUS_OK);
  YAPS_REQUIRE(strcmp(yaps_world_last_error(NULL), "") == 0);
  YAPS_REQUIRE(strcmp(yaps_world_last_error(world), "") == 0);

  const YapsActuatorCommand commands[2] = {{0U, 0U, 1.0, 12.0}, {1U, 0U, 1.0, 12.0}};
  uint32_t body_count = 99U;
  YAPS_REQUIRE(
      yaps_world_step(world, 0.001, commands, 2U, NULL, 0U, &body_count, NULL, 0U, NULL) ==
      YAPS_STATUS_CAPACITY_EXCEEDED);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "max_actuators") != NULL);

  /* A later success clears the message. */
  YAPS_REQUIRE(
      yaps_world_step(world, 0.001, commands, 1U, NULL, 0U, &body_count, NULL, 0U, NULL) == YAPS_STATUS_OK);
  YAPS_REQUIRE(strcmp(yaps_world_last_error(world), "") == 0);

  /* A world without a scene has no bodies to read. */
  body_count = 99U;
  YAPS_REQUIRE(yaps_world_read_body_states(world, NULL, 0U, &body_count) == YAPS_STATUS_OK);
  YAPS_REQUIRE(body_count == 0U);

  yaps_world_destroy(world);
  return 0;
}

static int check_mujoco_failure_reporting(const YapsWorldConfig* config) {
  YapsWorld* world = NULL;
  YapsBodyState states[2];
  YapsStepStats stats;
  uint32_t body_count = 99U;
  YAPS_REQUIRE(yaps_world_create(config, &world) == YAPS_STATUS_OK);

  /* Parser and compiler messages both reach the caller. */
  YAPS_REQUIRE(
      yaps_world_load_mjcf(world, "<mujoco><worldbody><nonsense/></worldbody></mujoco>") ==
      YAPS_STATUS_BACKEND_FAILURE);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "nonsense") != NULL);
  YAPS_REQUIRE(
      yaps_world_load_mjcf(
          world, "<mujoco><worldbody><body><freejoint/></body></worldbody></mujoco>") ==
      YAPS_STATUS_BACKEND_FAILURE);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "compile error") != NULL);

  YAPS_REQUIRE(yaps_world_load_mjcf(world, TWO_FREE_SPHERES_MJCF) == YAPS_STATUS_OK);
  YAPS_REQUIRE(strcmp(yaps_world_last_error(world), "") == 0);

  /* Two dynamic bodies do not fit in one slot, and the failed call must not advance time. */
  YAPS_REQUIRE(
      yaps_world_step(world, 0.001, NULL, 0U, states, 1U, &body_count, NULL, 0U, &stats) ==
      YAPS_STATUS_CAPACITY_EXCEEDED);
  YAPS_REQUIRE(body_count == 0U);
  YAPS_REQUIRE(yaps_world_last_error(world)[0] != '\0');
  YAPS_REQUIRE(
      yaps_world_step(world, 0.001, NULL, 0U, states, 2U, &body_count, NULL, 0U, &stats) == YAPS_STATUS_OK);
  YAPS_REQUIRE(body_count == 2U);
  YAPS_REQUIRE(stats.total_substeps_executed == 1ULL);
  YAPS_REQUIRE(stats.contact_buffer_full_warnings == 0U);
  YAPS_REQUIRE(stats.constraint_buffer_full_warnings == 0U);

  /* A setter is visible to a state read without another step. */
  YAPS_REQUIRE(
      yaps_world_set_body_pose(world, 1U, 7.0, 0.0, 5.0, 1.0, 0.0, 0.0, 0.0, 1U) ==
      YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_read_body_states(world, states, 2U, &body_count) == YAPS_STATUS_OK);
  YAPS_REQUIRE(body_count == 2U);
  YAPS_REQUIRE(fabs(states[1].position_x_meters - 7.0) < 1e-12);

  /* Divergence is reported, latched, and cleared by a reload. */
  YAPS_REQUIRE(
      yaps_world_set_body_wrench(world, 0U, 1e15, 0.0, 0.0, 0.0, 0.0, 0.0) == YAPS_STATUS_OK);
  body_count = 99U;
  YAPS_REQUIRE(
      yaps_world_step(world, 0.02, NULL, 0U, states, 2U, &body_count, NULL, 0U, &stats) ==
      YAPS_STATUS_SOLVER_DIVERGED);
  YAPS_REQUIRE(body_count == 0U);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "mjWARN_BADQACC") != NULL);
  YAPS_REQUIRE(
      yaps_world_set_body_wrench(world, 0U, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0) == YAPS_STATUS_OK);
  YAPS_REQUIRE(
      yaps_world_step(world, 0.02, NULL, 0U, states, 2U, &body_count, NULL, 0U, &stats) ==
      YAPS_STATUS_SOLVER_DIVERGED);
  YAPS_REQUIRE(
      yaps_world_read_body_states(world, states, 2U, &body_count) == YAPS_STATUS_SOLVER_DIVERGED);
  YAPS_REQUIRE(yaps_world_load_mjcf(world, TWO_FREE_SPHERES_MJCF) == YAPS_STATUS_OK);
  YAPS_REQUIRE(
      yaps_world_step(world, 0.02, NULL, 0U, states, 2U, &body_count, NULL, 0U, &stats) == YAPS_STATUS_OK);
  YAPS_REQUIRE(body_count == 2U);

  yaps_world_destroy(world);
  return 0;
}

static int check_robot_attachment(const YapsWorldConfig* config) {
  static const char ARENA[] =
      "<mujoco><worldbody><geom name='carpet' type='plane' size='5 5 0.1'/></worldbody></mujoco>";
  static const char ROBOT[] =
      "<mujoco><worldbody><geom name='floor' type='plane' size='1 1 0.1'/>"
      "<body name='robot' pos='9 9 9'><freejoint/>"
      "<geom type='box' size='0.3 0.3 0.05' pos='0 0 0.15' mass='40'/>"
      "<body name='lift' pos='0 0 0.2'><joint name='lift' type='slide' axis='0 0 1' ref='0.3'/>"
      "<geom type='box' size='0.1 0.1 0.1' mass='5' contype='0' conaffinity='0'/></body>"
      "</body></worldbody>"
      "<actuator><position name='lift' joint='lift' kp='5000' kv='300'/>"
      "<motor name='geared' joint='lift' gear='2'/></actuator></mujoco>";
  YapsRobotPlacement robot = {
      .mjcf_xml = ROBOT, .asset_directory = NULL, .root_body = "robot", .name_prefix = "r/",
      .origin_x_m = 1.0, .origin_y_m = 2.0, .origin_z_m = 0.0,
      .wheel_offset_x_m = 0.25, .wheel_offset_y_m = 0.25, .wheel_center_z_m = 0.05,
      .wheel_radius_m = 0.05, .middle_wheel_drop_m = YAPS_NO_MIDDLE_WHEELS};
  YapsWorld* world = NULL;
  YapsModelInfo info;
  YapsBodyState bodies[2];
  YapsJointState joints[1];
  YapsActuatorInfo actuator;
  uint32_t count = 99U;
  YapsMassProperties mass;
  YAPS_REQUIRE(yaps_world_create(config, &world) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_model_info(world, &info) == YAPS_STATUS_OK);
  YAPS_REQUIRE(info.body_count == 0U);

  robot.root_body = "chassis";
  YAPS_REQUIRE(
      yaps_world_load_mjcf_with_robot_v2(world, ARENA, &robot) == YAPS_STATUS_BACKEND_FAILURE);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "chassis") != NULL);
  robot.root_body = "lift";
  YAPS_REQUIRE(
      yaps_world_load_mjcf_with_robot_v2(world, ARENA, &robot) == YAPS_STATUS_BACKEND_FAILURE);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "freejoint") != NULL);
  robot.root_body = "robot";
  robot.origin_x_m = NAN;
  YAPS_REQUIRE(
      yaps_world_load_mjcf_with_robot_v2(world, ARENA, &robot) == YAPS_STATUS_NON_FINITE_INPUT);
  robot.origin_x_m = 1.0;

  YAPS_REQUIRE(yaps_world_load_mjcf_with_robot_v2(world, ARENA, &robot) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_model_info(world, &info) == YAPS_STATUS_OK);
  YAPS_REQUIRE(info.body_count == 2U);
  YAPS_REQUIRE(info.joint_count == 2U);
  YAPS_REQUIRE(info.scalar_joint_count == 1U);
  YAPS_REQUIRE(info.actuator_count == 2U);
  YAPS_REQUIRE(strcmp(yaps_world_object_name(world, YAPS_OBJECT_BODY, 0U), "r/robot") == 0);
  YAPS_REQUIRE(strcmp(yaps_world_object_name(world, YAPS_OBJECT_JOINT, 1U), "r/lift") == 0);
  YAPS_REQUIRE(strcmp(yaps_world_object_name(world, YAPS_OBJECT_ACTUATOR, 0U), "r/lift") == 0);
  YAPS_REQUIRE(strcmp(yaps_world_object_name(world, YAPS_OBJECT_ACTUATOR, 2U), "") == 0);

  YAPS_REQUIRE(yaps_world_actuator_info(world, 0U, &actuator) == YAPS_STATUS_OK);
  YAPS_REQUIRE(actuator.joint_id == 1U);
  YAPS_REQUIRE(actuator.is_motor == 0U);
  YAPS_REQUIRE(yaps_world_actuator_info(world, 1U, &actuator) == YAPS_STATUS_OK);
  YAPS_REQUIRE(actuator.is_motor == 1U);
  YAPS_REQUIRE(fabs(actuator.gear - 2.0) < 1e-12);
  YAPS_REQUIRE(yaps_world_actuator_info(world, 2U, &actuator) == YAPS_STATUS_INVALID_ARGUMENT);

  /* The four wheels weigh nothing. */
  YAPS_REQUIRE(yaps_world_mass_properties(world, 0U, &mass) == YAPS_STATUS_OK);
  YAPS_REQUIRE(fabs(mass.total_mass_kg - 45.0) < 1e-9);
  YAPS_REQUIRE(mass.total_center_m[2] > mass.own_center_m[2]);
  YAPS_REQUIRE(yaps_world_mass_properties(world, 2U, &mass) == YAPS_STATUS_INVALID_ARGUMENT);

  YAPS_REQUIRE(yaps_world_read_joint_states(world, joints, 1U, &count) == YAPS_STATUS_OK);
  YAPS_REQUIRE(count == 1U);
  YAPS_REQUIRE(joints[0].joint_id == 1U);
  YAPS_REQUIRE(fabs(joints[0].position - 0.3) < 1e-12);

  const YapsActuatorCommand command = {0U, 3U, 0.5, 12.0};
  YAPS_REQUIRE(
      yaps_world_step(world, 1.0, &command, 1U, bodies, 2U, &count, joints, 0U, NULL) ==
      YAPS_STATUS_CAPACITY_EXCEEDED);
  YAPS_REQUIRE(
      yaps_world_step(world, 1.0, &command, 1U, bodies, 2U, &count, joints, 1U, NULL) ==
      YAPS_STATUS_OK);
  YAPS_REQUIRE(count == 2U);
  YAPS_REQUIRE(fabs(joints[0].position - 0.5) < 0.02);
  YAPS_REQUIRE(fabs(bodies[0].position_x_meters - 1.0) < 1e-3);
  YAPS_REQUIRE(fabs(bodies[0].position_z_meters) < 0.005);

  /* A middle pair 4 cm lower lifts the middle of the robot by that much, without adding weight. */
  robot.middle_wheel_drop_m = NAN;
  YAPS_REQUIRE(
      yaps_world_load_mjcf_with_robot_v2(world, ARENA, &robot) == YAPS_STATUS_NON_FINITE_INPUT);
  {
    static const double WRONG_DROPS[] = {-0.5, -0.001, 0.05, 100.0};
    for (size_t i = 0; i < sizeof(WRONG_DROPS) / sizeof(WRONG_DROPS[0]); i++) {
      robot.middle_wheel_drop_m = WRONG_DROPS[i];
      YAPS_REQUIRE(
          yaps_world_load_mjcf_with_robot_v2(world, ARENA, &robot) == YAPS_STATUS_INVALID_ARGUMENT);
    }
  }
  /* Six wheels at the same height keep the robot where four wheels do. */
  robot.middle_wheel_drop_m = 0.0;
  YAPS_REQUIRE(yaps_world_load_mjcf_with_robot_v2(world, ARENA, &robot) == YAPS_STATUS_OK);
  YAPS_REQUIRE(
      yaps_world_step(world, 1.0, &command, 1U, bodies, 2U, &count, joints, 1U, NULL) ==
      YAPS_STATUS_OK);
  YAPS_REQUIRE(fabs(bodies[0].position_z_meters) < 0.005);
  robot.middle_wheel_drop_m = 0.04;
  YAPS_REQUIRE(yaps_world_load_mjcf_with_robot_v2(world, ARENA, &robot) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_mass_properties(world, 0U, &mass) == YAPS_STATUS_OK);
  YAPS_REQUIRE(fabs(mass.total_mass_kg - 45.0) < 1e-9);
  YAPS_REQUIRE(
      yaps_world_step(world, 1.0, &command, 1U, bodies, 2U, &count, joints, 1U, NULL) ==
      YAPS_STATUS_OK);
  YAPS_REQUIRE(fabs(bodies[0].position_z_meters - 0.04) < 0.008);

  yaps_world_destroy(world);
  return 0;
}

static int check_overlap(const YapsWorldConfig* config) {
  /* The robot 'a' is a box of 0.2 m. The post cannot move, the door swings and the ball is loose. */
  static const char SCENE[] =
      "<mujoco><worldbody><geom name='carpet' type='plane' size='9 9 0.1'/>"
      "<body name='a' pos='0 0 0.1'><freejoint/><geom type='box' size='0.1 0.1 0.1' mass='1'/></body>"
      "<body name='ball' pos='2 0 0.1'><freejoint/><geom type='sphere' size='0.1' mass='1'/></body>"
      "<geom name='post' type='box' size='0.1 0.1 1' pos='3 0 0'/>"
      "<body name='door' pos='5 0 0.5'><joint type='hinge' axis='0 0 1'/>"
      "<geom type='box' size='0.1 1 0.4' mass='1'/></body>"
      "</worldbody></mujoco>";
  YapsWorld* world = NULL;
  YapsOverlap found;
  YapsBodyState bodies[3];
  uint32_t count = 0U;
  YAPS_REQUIRE(yaps_world_create(config, &world) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_find_overlap(world, 0U, 0, 0, 0, 1, 0, 0, 0, &found) ==
               YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_world_load_mjcf(world, SCENE) == YAPS_STATUS_OK);

  YAPS_REQUIRE(
      yaps_world_find_overlap(world, 0U, 2.95, 0, 0.1, 1, 0, 0, 0, &found) == YAPS_STATUS_OK);
  YAPS_REQUIRE(strcmp(yaps_world_object_name(world, YAPS_OBJECT_GEOM, (uint32_t)found.geom_id),
                      "post") == 0);
  YAPS_REQUIRE(found.body_index == -1);
  YAPS_REQUIRE(fabs(found.depth_m - 0.15) < 1e-6);
  YAPS_REQUIRE(
      yaps_world_find_overlap(world, 0U, 4.85, 0, 0.1, 1, 0, 0, 0, &found) == YAPS_STATUS_OK);
  YAPS_REQUIRE(strcmp(yaps_world_object_name(world, YAPS_OBJECT_BODY, (uint32_t)found.body_index),
                      "door") == 0);
  YAPS_REQUIRE(fabs(found.depth_m - 0.05) < 1e-6);

  /* Loose objects, the floor and a gap are no overlap. */
  YAPS_REQUIRE(
      yaps_world_find_overlap(world, 0U, 2.0, 0, 0.05, 1, 0, 0, 0, &found) == YAPS_STATUS_OK);
  YAPS_REQUIRE(found.geom_id == -1 && found.depth_m == 0.0);
  YAPS_REQUIRE(
      yaps_world_find_overlap(world, 0U, 2.79, 0, 0.1, 1, 0, 0, 0, &found) == YAPS_STATUS_OK);
  YAPS_REQUIRE(found.geom_id == -1);

  YAPS_REQUIRE(yaps_world_find_overlap(world, 0U, NAN, 0, 0, 1, 0, 0, 0, &found) ==
               YAPS_STATUS_NON_FINITE_INPUT);
  YAPS_REQUIRE(yaps_world_find_overlap(world, 2U, 0, 0, 0, 1, 0, 0, 0, &found) ==
               YAPS_STATUS_INVALID_ARGUMENT);

  /* The robot has not moved. */
  YAPS_REQUIRE(yaps_world_read_body_states(world, bodies, 3U, &count) == YAPS_STATUS_OK);
  YAPS_REQUIRE(count == 3U);
  YAPS_REQUIRE(bodies[0].position_x_meters == 0.0 && bodies[0].position_z_meters == 0.1);

  yaps_world_destroy(world);
  return 0;
}

/* Input checks and the results without a scene, which are the same with and without MuJoCo. */
static int check_raycast_arguments(const YapsWorldConfig* config) {
  const uint32_t everything = YAPS_RAYCAST_GROUPS_MASK | YAPS_RAYCAST_HIT_STATIC;
  const YapsRaycastRequest good = {{0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, 5.0, -1, everything};
  YapsRaycastRequest rays[2] = {good, good};
  YapsRaycastHit hits[2] = {{7.0, {7.0, 7.0, 7.0}, 7, 7}, {7.0, {7.0, 7.0, 7.0}, 7, 7}};
  YapsWorld* world = NULL;
  YAPS_REQUIRE(yaps_world_create(config, &world) == YAPS_STATUS_OK);

  YAPS_REQUIRE(yaps_raycast_batch(NULL, rays, 2U, hits) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_raycast_batch(world, NULL, 2U, hits) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, 2U, NULL) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_raycast_batch(world, NULL, 0U, NULL) == YAPS_STATUS_OK);

  rays[1].origin[2] = NAN;
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, 2U, hits) == YAPS_STATUS_NON_FINITE_INPUT);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "ray 1") != NULL);
  rays[1] = good;
  rays[1].max_distance_m = INFINITY;
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, 2U, hits) == YAPS_STATUS_NON_FINITE_INPUT);
  rays[1].max_distance_m = 0.0;
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, 2U, hits) == YAPS_STATUS_INVALID_ARGUMENT);
  rays[1] = good;
  rays[1].direction[0] = 0.0; /* MuJoCo would end the process for this one. */
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, 2U, hits) == YAPS_STATUS_INVALID_ARGUMENT);
  rays[1] = good;
  rays[1].flags = YAPS_RAYCAST_HIT_STATIC;
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, 2U, hits) == YAPS_STATUS_INVALID_ARGUMENT);
  rays[1].flags = everything | 0x40U;
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, 2U, hits) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(hits[0].hit_distance_m == 7.0 && hits[1].hit_geom_id == 7);

  rays[1] = good;
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, 2U, hits) == YAPS_STATUS_OK);
  YAPS_REQUIRE(strcmp(yaps_world_last_error(world), "") == 0);
  YAPS_REQUIRE(hits[1].hit_distance_m == -1.0 && hits[1].normal[0] == 0.0);
  YAPS_REQUIRE(hits[1].hit_geom_id == -1 && hits[1].hit_body_id == -1);

  yaps_world_destroy(world);
  return 0;
}

/* Input checks that are the same with and without MuJoCo. */
static int check_ball_lift_arguments(const YapsWorldConfig* config) {
  double values[YAPS_FLUID_VALUES];
  YapsWorld* world = NULL;
  YAPS_REQUIRE(yaps_world_create(config, &world) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_load_mjcf(world, TWO_FREE_SPHERES_MJCF) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_set_ball_lift(NULL, 0U, 0.45, 2.2) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, NAN, 2.2) == YAPS_STATUS_NON_FINITE_INPUT);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, 0.45, INFINITY) == YAPS_STATUS_NON_FINITE_INPUT);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, -0.1, 2.2) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, 0.45, 0.0) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "lift slope") != NULL);
  YAPS_REQUIRE(yaps_world_read_fluid_coefficients(NULL, 0U, values) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_world_read_fluid_coefficients(world, 0U, NULL) == YAPS_STATUS_INVALID_ARGUMENT);
  yaps_world_destroy(world);
  return 0;
}

static int check_raycast_hits(const YapsWorldConfig* config) {
  /* The wall's near face is at x = 2.9. The box around the origin is 0.4 m wide. */
  static const char SCENE[] =
      "<mujoco><worldbody>"
      "<geom name='wall' type='box' size='0.1 9 9' pos='3 0 0' group='1'/>"
      "<body name='box' pos='0 0 5'><freejoint/>"
      "<geom name='box' type='box' size='0.2 0.2 0.2' mass='1'/></body>"
      "</worldbody></mujoco>";
  const uint32_t everything = YAPS_RAYCAST_GROUPS_MASK | YAPS_RAYCAST_HIT_STATIC;
  const YapsRaycastRequest rays[] = {
      {{0.0, 0.0, 0.0}, {3.0, 4.0, 0.0}, 9.0, -1, everything},  /* Oblique, not a unit vector. */
      {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 2.8, -1, everything},  /* Too short. */
      {{0.0, 0.0, 5.0}, {1.0, 0.0, 0.0}, 9.0, -1, everything},  /* Starts inside the box. */
      {{0.0, 0.0, 5.0}, {1.0, 0.0, 0.0}, 9.0, 1, everything},   /* Passes through the box. */
      {{0.0, 0.0, 0.0}, {1e200, 0.0, 0.0}, 9.0, -1, 0x1U},      /* The wall is static. */
      {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 9.0, -1, 0x1U | YAPS_RAYCAST_HIT_STATIC}, /* Group 1. */
      {{0.0, 0.0, 0.0}, {1e200, 0.0, 0.0}, 9.0, -1, 0x2U | YAPS_RAYCAST_HIT_STATIC}};
  enum { RAYS = sizeof(rays) / sizeof(rays[0]) };
  static const double DISTANCES[RAYS] = {2.9 / 0.6, -1.0, 0.2, 2.9, -1.0, -1.0, 2.9};
  static const int32_t BODIES[RAYS] = {0, -1, 1, 0, -1, -1, 0};
  YapsRaycastHit hits[RAYS];
  YapsRaycastRequest bad = rays[0];
  YapsWorld* world = NULL;
  YAPS_REQUIRE(yaps_world_create(config, &world) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_load_mjcf(world, SCENE) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_raycast_batch(world, rays, RAYS, hits) == YAPS_STATUS_OK);
  for (int i = 0; i < RAYS; ++i) {
    YAPS_REQUIRE(fabs(hits[i].hit_distance_m - DISTANCES[i]) < 1e-12);
    YAPS_REQUIRE(hits[i].hit_body_id == BODIES[i]);
    YAPS_REQUIRE((hits[i].hit_geom_id < 0) == (BODIES[i] < 0));
  }
  YAPS_REQUIRE(hits[0].normal[0] == -1.0 && hits[0].normal[1] == 0.0);
  YAPS_REQUIRE(strcmp(yaps_world_object_name(world, YAPS_OBJECT_GEOM, (uint32_t)hits[0].hit_geom_id),
                      "wall") == 0);

  /* A moved body is seen without a step. */
  YAPS_REQUIRE(yaps_world_set_body_pose(world, 0U, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1U) ==
               YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_raycast_batch(world, &rays[1], 1U, hits) == YAPS_STATUS_OK);
  YAPS_REQUIRE(fabs(hits[0].hit_distance_m - 0.8) < 1e-12 && hits[0].hit_body_id == 1);

  bad.exclude_body_id = 2;
  YAPS_REQUIRE(yaps_raycast_batch(world, &bad, 1U, hits) == YAPS_STATUS_INVALID_ARGUMENT);
  bad.exclude_body_id = -2;
  YAPS_REQUIRE(yaps_raycast_batch(world, &bad, 1U, hits) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "ray 0") != NULL);

  yaps_world_destroy(world);
  return 0;
}

#define BALL_SCENE(OPTIONS)                                                                  \
  "<mujoco><option gravity='0 0 0' density='1.225' " OPTIONS "/><worldbody>"                 \
  "<body name='ball'><freejoint/><geom type='sphere' size='0.075' mass='0.2'"                \
  " fluidshape='ellipsoid' fluidcoef='0.2 0.2 0.06 0.1 0.8'/></body>"                        \
  "<body name='box' pos='3 0 0'><freejoint/><geom type='box' size='1 1 1' mass='1'/></body>" \
  "<body name='offset' pos='9 0 0'><freejoint/>"                                             \
  "<geom type='sphere' size='0.1' pos='0.1 0 0' mass='1'/></body>"                           \
  "</worldbody></mujoco>"

static int check_ball_lift(const YapsWorldConfig* arena) {
  YapsWorldConfig config = *arena;
  YapsBodyState states[4];
  double fluid[YAPS_FLUID_VALUES];
  uint32_t count = 0;
  YapsWorld* world = NULL;
  config.gravity_z_meters_per_sec_sq = 0.0;
  YAPS_REQUIRE(yaps_world_create(&config, &world) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, 0.45, 2.2) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_world_load_mjcf(world, BALL_SCENE("")) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_read_fluid_coefficients(world, 0U, fluid) == YAPS_STATUS_OK);
  YAPS_REQUIRE(fluid[5] == 0.8 && fluid[6] > 0.0);

  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 1U, 0.45, 2.2) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 2U, 0.45, 2.2) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "one sphere") != NULL);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 3U, 0.45, 2.2) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, UINT32_MAX, 0.45, 2.2) ==
               YAPS_STATUS_INVALID_ARGUMENT);

  /* Only the Magnus lift and the added mass change. The second call replaces the first. */
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, 9.0, 2.2) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, 0.45, 2.2) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_read_fluid_coefficients(world, 0U, fluid) == YAPS_STATUS_OK);
  YAPS_REQUIRE(fluid[0] == 1.0 && fluid[1] == 0.2 && fluid[2] == 0.2 && fluid[3] == 0.06);
  YAPS_REQUIRE(fluid[4] == 0.1);
  for (int i = 5; i <= 8; ++i) {
    YAPS_REQUIRE(fluid[i] == 0.0);
  }

  /* One step of a ball that is turned, so that its body axes are not the world axes. */
  {
    const double lift = 0.5 * 1.225 * 3.14159265358979323846 * 0.075 * 0.075 * 100.0 * 0.45 *
                        (1.0 - exp(-2.2 * 0.075 * 300.0 / 10.0));
    const double added_mass =
        0.5 * 1.225 * (4.0 / 3.0) * 3.14159265358979323846 * 0.075 * 0.075 * 0.075;
    YAPS_REQUIRE(yaps_world_set_body_pose(world, 0U, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 1U) ==
                 YAPS_STATUS_OK);
    YAPS_REQUIRE(yaps_world_set_body_velocity(world, 0U, 10.0, 0.0, 0.0, 0.0, -300.0, 0.0) ==
                 YAPS_STATUS_OK);
    YAPS_REQUIRE(yaps_world_step(world, config.substep_seconds, NULL, 0U, states, 4U, &count, NULL,
                                 0U, NULL) == YAPS_STATUS_OK);
    YAPS_REQUIRE(fabs(states[0].linear_velocity_z_mps * (0.2 + added_mass) /
                          config.substep_seconds - lift) < 1e-9);
    YAPS_REQUIRE(fabs(states[0].linear_velocity_y_mps) < 1e-12);
  }

  YAPS_REQUIRE(yaps_world_load_mjcf(world, BALL_SCENE("")) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_read_fluid_coefficients(world, 0U, fluid) == YAPS_STATUS_OK);
  YAPS_REQUIRE(fluid[5] == 0.8); /* A load starts over, with 0.8 - 0.5 of MuJoCo's own lift. */
  YAPS_REQUIRE(yaps_world_set_body_velocity(world, 0U, 10.0, 0.0, 0.0, 0.0, -300.0, 0.0) ==
               YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_step(world, config.substep_seconds, NULL, 0U, states, 4U, &count, NULL, 0U,
                               NULL) == YAPS_STATUS_OK);
  {
    const double volume = (4.0 / 3.0) * 3.14159265358979323846 * 0.075 * 0.075 * 0.075;
    const double lift = 0.3 * 1.225 * volume * 3000.0;
    YAPS_REQUIRE(fabs(states[0].linear_velocity_z_mps * 0.2 / config.substep_seconds - lift) <
                 0.01 * lift);
  }
  YAPS_REQUIRE(yaps_world_load_mjcf(world, BALL_SCENE("integrator='RK4'")) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, 0.45, 2.2) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "RK4") != NULL);
  YAPS_REQUIRE(yaps_world_load_mjcf(world, TWO_FREE_SPHERES_MJCF) == YAPS_STATUS_OK);
  YAPS_REQUIRE(yaps_world_set_ball_lift(world, 0U, 0.45, 2.2) == YAPS_STATUS_INVALID_ARGUMENT);
  YAPS_REQUIRE(strstr(yaps_world_last_error(world), "air density") != NULL);
  yaps_world_destroy(world);
  return 0;
}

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
      yaps_world_step(world, 0.02, &bad_cmd, 1U, states, 4U, &body_count, NULL, 0U, &stats) ==
      YAPS_STATUS_NON_FINITE_INPUT);

  /* A timestamp or microseconds by mistake, up to a value whose substep count overflows. */
  const double too_long[] = {10.001, 3600.0, 20000.0, 1e16, 1e300};
  for (size_t i = 0; i < sizeof(too_long) / sizeof(too_long[0]); ++i) {
    YAPS_REQUIRE(yaps_world_step(world, too_long[i], NULL, 0U, states, 4U, &body_count, NULL, 0U,
                                 &stats) == YAPS_STATUS_INVALID_ARGUMENT);
  }

  /* Verify nominal 20 ms WPILib loop advances exactly 20 x 1 ms substeps. */
  YapsActuatorCommand good_cmd = {
      .actuator_id = 0U,
      .control_mode = 0U,
      .command_value = 6.0,
      .bus_voltage_volts = 12.4
  };
  YAPS_REQUIRE(
      yaps_world_step(world, 0.02, &good_cmd, 1U, states, 4U, &body_count, NULL, 0U, &stats) ==
      YAPS_STATUS_OK);
  YAPS_REQUIRE(body_count == 0U);
  YAPS_REQUIRE(stats.total_substeps_executed == 20ULL);
  YAPS_REQUIRE(fabs(stats.simulated_time_seconds - 0.02) < 1e-12);

  yaps_world_destroy(world);

  YAPS_REQUIRE(check_struct_layouts() == 0);
  YAPS_REQUIRE(check_world_config_and_command_limits(config) == 0);
  YAPS_REQUIRE(check_raycast_arguments(&config) == 0);
  if (yaps_backend_is_mujoco_enabled() != 0) {
    YAPS_REQUIRE(check_raycast_hits(&config) == 0);
  }
  YAPS_REQUIRE(check_ball_lift_arguments(&config) == 0);
  if (yaps_backend_is_mujoco_enabled() != 0) {
    YAPS_REQUIRE(check_ball_lift(&config) == 0);
    YAPS_REQUIRE(check_mujoco_failure_reporting(&config) == 0);
    YAPS_REQUIRE(check_robot_attachment(&config) == 0);
    YAPS_REQUIRE(check_overlap(&config) == 0);
  }
  printf("yaps_abi_smoke_test: PASS (mujoco=%d)\n", (int)yaps_backend_is_mujoco_enabled());
  return 0;
}
