// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

import net.ltgt.gradle.errorprone.errorprone

plugins {
    alias(libs.plugins.spotless)
    alias(libs.plugins.errorprone) apply false
}

allprojects {
    group = "yaps"
    version = "0.1.0-SNAPSHOT"

    repositories {
        mavenCentral()
        maven("https://frcmaven.wpi.edu/artifactory/development")
    }
}

subprojects {
    // Teams download the libraries from Maven. The projects in examples/ are only built and tested.
    val isPublished = !projectDir.startsWith(rootDir.resolve("examples"))

    apply(plugin = "java-library")
    apply(plugin = "checkstyle")
    apply(plugin = "com.diffplug.spotless")
    apply(plugin = "net.ltgt.errorprone")


    if (isPublished) {
        apply(plugin = "maven-publish")
        extensions.configure<org.gradle.api.publish.PublishingExtension> {
            publications {
                create<org.gradle.api.publish.maven.MavenPublication>("mavenJava") {
                    from(components["java"])
                }
            }
            repositories {
                maven {
                    name = "pages"
                    url = uri(rootProject.layout.buildDirectory.dir("pages-repo/maven/releases"))
                }
            }
        }
    }

    extensions.configure<JavaPluginExtension> {
        toolchain {
            languageVersion.set(JavaLanguageVersion.of(25))
        }
        if (isPublished) {
            withJavadocJar()
            withSourcesJar()
        }
    }

    extensions.configure<CheckstyleExtension> {
        toolVersion = rootProject.libs.versions.checkstyle.get()
        configFile = rootProject.file("config/checkstyle/checkstyle.xml")
        maxWarnings = 0
        isIgnoreFailures = false
    }

    extensions.configure<com.diffplug.gradle.spotless.SpotlessExtension> {
        java {
            licenseHeaderFile(
                rootProject.file("config/license-header.txt"),
                "(package |import |public |@|/\\*\\*)"
            )
            googleJavaFormat()
            removeUnusedImports()
            forbidWildcardImports()
        }
    }

    dependencies {
        add("api", rootProject.libs.jspecify)
        add("errorprone", rootProject.libs.errorprone.core)
        add("errorprone", rootProject.libs.nullaway)
        add("testImplementation", platform(rootProject.libs.junit.bom))
        add("testImplementation", rootProject.libs.junit.jupiter)
        add("testRuntimeOnly", rootProject.libs.junit.platform.launcher)
        add("testImplementation", rootProject.libs.archunit.junit5)
    }

    tasks.withType<JavaCompile>().configureEach {
        options.encoding = "UTF-8"
        options.compilerArgs.addAll(listOf("-Xlint:all", "-Werror"))
        options.errorprone {
            option("NullAway:AnnotatedPackages", "yaps,first")
            error("NullAway", "ReturnValueIgnored", "ReferenceEquality")
        }
    }

    tasks.withType<Javadoc>().configureEach {
        (options as StandardJavadocDocletOptions).apply {
            addStringOption("Xdoclint:all", "-quiet")
            addBooleanOption("Werror", true)
        }
    }

    tasks.withType<Test>().configureEach {
        useJUnitPlatform()
        jvmArgs("--enable-native-access=ALL-UNNAMED")
        val nativeLib = System.getProperty("yaps.native.library")
        if (!nativeLib.isNullOrBlank()) {
            systemProperty("yaps.native.library", nativeLib)
        }
    }
}
