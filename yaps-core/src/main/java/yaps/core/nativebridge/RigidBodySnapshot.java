// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

/**
 * Immutable 6-DoF rigid-body kinematic snapshot read back from the native physics kernel in the
 * WPILib Center/Red NWU coordinate frame.
 *
 * @param bodyId stable dynamic body identifier
 * @param contactFlags bitmask of active contact surfaces
 * @param positionXMeters world X position in meters
 * @param positionYMeters world Y position in meters
 * @param positionZMeters world Z position in meters
 * @param quaternionW orientation quaternion W component
 * @param quaternionX orientation quaternion X component
 * @param quaternionY orientation quaternion Y component
 * @param quaternionZ orientation quaternion Z component
 * @param linearVelocityXMps world linear X velocity in m/s
 * @param linearVelocityYMps world linear Y velocity in m/s
 * @param linearVelocityZMps world linear Z velocity in m/s
 * @param angularVelocityXRps world angular X velocity in rad/s
 * @param angularVelocityYRps world angular Y velocity in rad/s
 * @param angularVelocityZRps world angular Z velocity in rad/s
 */
public record RigidBodySnapshot(
    int bodyId,
    int contactFlags,
    double positionXMeters,
    double positionYMeters,
    double positionZMeters,
    double quaternionW,
    double quaternionX,
    double quaternionY,
    double quaternionZ,
    double linearVelocityXMps,
    double linearVelocityYMps,
    double linearVelocityZMps,
    double angularVelocityXRps,
    double angularVelocityYRps,
    double angularVelocityZRps) {}
