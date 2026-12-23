// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

rootProject.name = "yaps"

include(
    "yaps-spi",
    "yaps-core",
    "yaps-adapters",
    "swerve-sim",
)

// CI compiles, tests and runs the example, but never publishes it.
project(":swerve-sim").projectDir = file("examples/swerve-sim")
