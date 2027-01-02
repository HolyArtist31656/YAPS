// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.architecture;

import static com.tngtech.archunit.lang.syntax.ArchRuleDefinition.classes;
import static com.tngtech.archunit.lang.syntax.ArchRuleDefinition.methods;
import static com.tngtech.archunit.lang.syntax.ArchRuleDefinition.noClasses;

import com.tngtech.archunit.core.importer.ImportOption;
import com.tngtech.archunit.junit.AnalyzeClasses;
import com.tngtech.archunit.junit.ArchTest;
import com.tngtech.archunit.lang.ArchRule;

/**
 * Compile-time and bytecode-level architecture governance tests enforcing YAPS naming hygiene,
 * deterministic simulation boundaries, and core-to-season package isolation.
 */
@AnalyzeClasses(packages = "yaps", importOptions = ImportOption.DoNotIncludeTests.class)
public final class ArchitectureGovernanceTest {

  /** Matches "Rebuilt" in any case and every year from 2020 to 2029. */
  private static final String SEASON_NAME = "(?i).*(rebuilt|202[0-9]).*";

  private ArchitectureGovernanceTest() {}

  /** Permanent library types must never embed version, draft, year, or temporary suffixes. */
  @ArchTest
  static final ArchRule PERMANENT_TYPES_MUST_NOT_HAVE_VERSION_OR_DRAFT_SUFFIXES =
      classes()
          .should()
          .haveNameNotMatching(".*(V[0-9]+|Draft[0-9]*|20[2-9][0-9]|Temp|Legacy|New)$");

  /** Core engine packages must never depend on any season-specific field pack. */
  @ArchTest
  static final ArchRule CORE_MUST_NOT_DEPEND_ON_SEASON_FIELD_PACKS =
      noClasses()
          .that()
          .resideInAPackage("yaps.core..")
          .should()
          .dependOnClassesThat()
          .resideInAPackage("yaps.fieldpack..");

  /** A name of one season would be wrong again after the next kickoff. */
  @ArchTest
  static final ArchRule CORE_PUBLIC_TYPES_MUST_NOT_NAME_A_SEASON =
      classes()
          .that()
          .resideInAPackage("yaps.core..")
          .and()
          .arePublic()
          .and()
          .areNotAnnotatedWith(Deprecated.class)
          .should()
          .haveNameNotMatching(SEASON_NAME);

  /** The same for methods, except in types that are deprecated as a whole. */
  @ArchTest
  static final ArchRule CORE_PUBLIC_METHODS_MUST_NOT_NAME_A_SEASON =
      methods()
          .that()
          .areDeclaredInClassesThat()
          .resideInAPackage("yaps.core..")
          .and()
          .areDeclaredInClassesThat()
          .areNotAnnotatedWith(Deprecated.class)
          .and()
          .arePublic()
          .and()
          .areNotAnnotatedWith(Deprecated.class)
          .should()
          .haveNameNotMatching(SEASON_NAME);

  /** The SPI must stay usable without WPILib, so it only knows the JDK and the null annotations. */
  @ArchTest
  static final ArchRule SPI_MUST_ONLY_DEPEND_ON_THE_JDK =
      classes()
          .that()
          .resideInAPackage("yaps.spi..")
          .should()
          .onlyDependOnClassesThat()
          .resideInAnyPackage("java..", "yaps.spi..", "org.jspecify..");

  /** NetworkTables, the HAL, WPILibJ and vendor simulations belong to the adapters module. */
  @ArchTest
  static final ArchRule CORE_MAY_ONLY_USE_WPILIB_UNITS_AND_MATH =
      classes()
          .that()
          .resideInAPackage("yaps.core..")
          .should()
          .onlyDependOnClassesThat()
          .resideInAnyPackage(
              "java..",
              "yaps.spi..",
              "yaps.core..",
              "org.jspecify..",
              "org.wpilib.units..",
              "org.wpilib.math.geometry..",
              "org.wpilib.math.kinematics..",
              "org.wpilib.math.system..");

  /** WPILib JNI classes stop the JVM when their native library is missing. */
  @ArchTest
  static final ArchRule CORE_MUST_NOT_USE_WPILIB_NATIVES =
      noClasses()
          .that()
          .resideInAPackage("yaps.core..")
          .should()
          .dependOnClassesThat()
          .haveNameMatching("org\\.wpilib\\..*JNI.*");

  /** Captures run on build machines without any WPILib library. */
  @ArchTest
  static final ArchRule TEASER_CAPTURE_MUST_NOT_USE_WPILIB =
      noClasses()
          .that()
          .resideInAPackage("yaps.core.teaser..")
          .should()
          .dependOnClassesThat()
          .resideInAPackage("org.wpilib..");

  /** Deterministic physics packages must not read wall-clock nanoTime or unseeded Math.random. */
  @ArchTest
  static final ArchRule PHYSICS_CORE_MUST_NOT_CALL_WALL_CLOCK_OR_UNSEEDED_RANDOM =
      noClasses()
          .that()
          .resideInAPackage("yaps.core..")
          .should()
          .callMethod(System.class, "nanoTime")
          .orShould()
          .callMethod(System.class, "currentTimeMillis")
          .orShould()
          .callMethod(Math.class, "random");
}
