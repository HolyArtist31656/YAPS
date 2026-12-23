// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

dependencies {
    api(project(":yaps-spi"))
    api(project(":yaps-core"))

    compileOnly(libs.wpilib.ntcore)

    testImplementation(libs.wpilib.ntcore)
    testRuntimeOnly(libs.bundles.wpimath.runtime)
}

// NetworkTables tests publish to a real instance, which needs the ntcore JNI library.
val wpilibPlatform: String = run {
    val os = System.getProperty("os.name")
    val arm = System.getProperty("os.arch") in setOf("aarch64", "arm64")
    when {
        os.startsWith("Windows") -> if (arm) "windowsarm64" else "windowsx86-64"
        os.startsWith("Mac") -> "osxuniversal"
        else -> if (arm) "linuxarm64" else "linuxx86-64"
    }
}

val ntcoreTestNatives: Configuration by configurations.creating { isTransitive = false }

dependencies {
    for (library in listOf("wpiutil", "wpinet", "datalog", "ntcore")) {
        ntcoreTestNatives(
            "org.wpilib.$library:$library-cpp:${libs.versions.wpilib.get()}:$wpilibPlatform@zip"
        )
    }
}

val extractNtcoreTestNatives by tasks.registering(Sync::class) {
    from(provider { ntcoreTestNatives.map { zipTree(it) } }) {
        include("**/shared/*.so", "**/shared/*.dll", "**/shared/*.dylib")
        eachFile { path = name }
        includeEmptyDirs = false
    }
    into(layout.buildDirectory.dir("ntcore-test-natives"))
}

// The example in examples/swerve-sim starts a NetworkTables server with the same libraries.
val ntcoreNatives: Configuration by configurations.creating {
    isCanBeResolved = false
}

artifacts {
    add(ntcoreNatives.name, extractNtcoreTestNatives)
}

tasks.named<Test>("test") {
    dependsOn(extractNtcoreTestNatives)
    val natives = layout.buildDirectory.dir("ntcore-test-natives").get().asFile.path
    systemProperty("java.library.path", natives)
    // Windows looks for the DLLs that ntcorejni.dll needs on the PATH, and spells it "Path".
    val pathName = environment.keys.firstOrNull { it.equals("PATH", ignoreCase = true) } ?: "PATH"
    environment(pathName, natives + File.pathSeparator + (System.getenv("PATH") ?: ""))
}
