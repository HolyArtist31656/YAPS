// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

plugins {
    application
}

/** The ntcore JNI libraries, which NetworkTables needs. */
val ntcoreNatives: Configuration by configurations.creating

dependencies {
    implementation(project(":yaps-adapters"))
    implementation(libs.wpilib.math)
    implementation(libs.wpilib.units)
    implementation(libs.wpilib.util)
    implementation(libs.wpilib.ntcore)
    runtimeOnly(libs.bundles.wpimath.runtime)

    ntcoreNatives(project(path = ":yaps-adapters", configuration = "ntcoreNatives"))
}

application {
    mainClass = "first.Main"
    applicationDefaultJvmArgs = listOf("--enable-native-access=ALL-UNNAMED")
}

/** Lets this Java process load the native libraries in these folders. */
fun <T> T.loadLibrariesFrom(folders: FileCollection) where T : Task, T : JavaForkOptions {
    inputs.files(ntcoreNatives)
    doFirst {
        systemProperty("java.library.path", folders.asPath)
        // Windows looks for the DLLs that ntcorejni.dll needs on the PATH, and spells it "Path".
        val pathName = environment.keys.firstOrNull { it.equals("PATH", ignoreCase = true) } ?: "PATH"
        environment(pathName, folders.asPath + File.pathSeparator + (System.getenv("PATH") ?: ""))
    }
}

tasks.named<Test>("test") {
    loadLibrariesFrom(ntcoreNatives)
}

tasks.named<JavaExec>("run") {
    val library = System.getProperty("yaps.native.library")
    if (!library.isNullOrBlank()) {
        systemProperty("yaps.native.library", library)
    }
    // CMake puts the YAPS library in one of these folders when you build it from source.
    val build = rootProject.file("yaps-native/build")
    loadLibrariesFrom(ntcoreNatives + files(build, build.resolve("Release")))
}
