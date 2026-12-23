// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

dependencies {
    api(project(":yaps-spi"))

    // Pure Java JARs. wpimath classes implement interfaces from wpiutil, so it is needed to compile.
    api(libs.wpilib.units)
    api(libs.wpilib.math)
    api(libs.wpilib.util)

    // WPILib POMs list no dependencies. Robot projects get these from GradleRIO.
    testRuntimeOnly(libs.bundles.wpimath.runtime)
}
