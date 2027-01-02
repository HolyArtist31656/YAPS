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

tasks.register<JavaExec>("runTeaserScenarios") {
    group = "application"
    description = "Simulates the showcase scenes in MuJoCo and writes them to build/teaser-captures."
    classpath = sourceSets.main.get().runtimeClasspath
    mainClass.set("yaps.core.teaser.TeaserScenarios")
    javaLauncher.set(javaToolchains.launcherFor(java.toolchain))
    jvmArgs("--enable-native-access=ALL-UNNAMED")
    // Without the property, use the library that CMake puts in yaps-native/build.
    val builtLibrary =
        rootProject.file("yaps-native/build/" + System.mapLibraryName("yaps_native"))
    val nativeLibrary = System.getProperty("yaps.native.library")
    if (!nativeLibrary.isNullOrBlank()) {
        systemProperty("yaps.native.library", rootProject.file(nativeLibrary).path)
    } else if (builtLibrary.isFile) {
        systemProperty("yaps.native.library", builtLibrary.path)
    }
    args(rootProject.layout.buildDirectory.dir("teaser-captures").get().asFile.path)
    // The captures have to come from a run of this build, never from an earlier one.
    outputs.upToDateWhen { false }
}
