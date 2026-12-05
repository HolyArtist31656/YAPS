// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

val wpilibVersion = "2027.0.0-alpha-8"

dependencies {
    api(project(":yaps-spi"))
    api(project(":yaps-core"))

    compileOnly("org.wpilib.wpiutil:wpiutil-java:$wpilibVersion")
    compileOnly("org.wpilib.wpiunits:wpiunits-java:$wpilibVersion")
    compileOnly("org.wpilib.wpimath:wpimath-java:$wpilibVersion")
    compileOnly("org.wpilib.ntcore:ntcore-java:$wpilibVersion")

    testImplementation("org.wpilib.wpiutil:wpiutil-java:$wpilibVersion")
    testImplementation("org.wpilib.wpiunits:wpiunits-java:$wpilibVersion")
    testImplementation("org.wpilib.wpimath:wpimath-java:$wpilibVersion")
    testImplementation("org.wpilib.ntcore:ntcore-java:$wpilibVersion")

    testRuntimeOnly("us.hebi.quickbuf:quickbuf-runtime:1.3.3")
    testRuntimeOnly("org.ejml:ejml-simple:0.43.1")
    testRuntimeOnly("com.fasterxml.jackson.core:jackson-databind:2.18.2")
}
