// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

/**
 * What a MuJoCo actuator does with its command.
 *
 * @param jointName MJCF name of the joint it drives, or an empty string if it drives none
 * @param motor whether the force is the command times the gear, as for the MJCF {@code <motor>}
 * @param gear factor between the command and the force on the joint
 */
public record ActuatorProperties(String jointName, boolean motor, double gear) {}
