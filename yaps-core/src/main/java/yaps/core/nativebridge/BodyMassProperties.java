// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.nativebridge;

/**
 * Mass of a body and everything attached to it, in the frame of that body.
 *
 * @param totalMassKilograms mass of the body and everything attached to it
 * @param totalCenterXMeters X of their common center of mass at the current joint positions
 * @param totalCenterYMeters Y of that center
 * @param totalCenterZMeters Z of that center
 * @param ownCenterXMeters X of the center of mass of the body alone, where wrenches act
 * @param ownCenterYMeters Y of that center
 * @param ownCenterZMeters Z of that center
 */
public record BodyMassProperties(
    double totalMassKilograms,
    double totalCenterXMeters,
    double totalCenterYMeters,
    double totalCenterZMeters,
    double ownCenterXMeters,
    double ownCenterYMeters,
    double ownCenterZMeters) {}
