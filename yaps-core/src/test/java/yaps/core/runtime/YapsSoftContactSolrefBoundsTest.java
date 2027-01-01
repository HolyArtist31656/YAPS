// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.runtime;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import yaps.core.field.AllianceColor;
import yaps.core.field.ArenaFieldConfig;
import yaps.core.gamepiece.CompliantIntakeRollerModel;
import yaps.core.gamepiece.DeformableGamePieceMjcfBuilder;
import yaps.core.gamepiece.DeformableGamePieceMjcfBuilder.FoamMaterialPreset;
import yaps.core.gamepiece.GamePieceContactPreset;
import yaps.core.gamepiece.GamePieceVariationSpec;
import yaps.core.gamepiece.HuntCrossleyContactModel;
import yaps.core.gamepiece.UnilateralClimberCableModel;
import yaps.core.nativebridge.PhysicsKernelConfig;
import yaps.core.scene.ArticulatedArmSpec;
import yaps.core.scene.CascadingElevatorSpec;
import yaps.core.scene.FieldBoundarySpec;
import yaps.core.scene.FieldMaterialPreset;
import yaps.core.scene.MjcfSceneBuilder;
import yaps.core.scene.SurfaceMaterial;

/**
 * Verifies MuJoCo soft-contact {@code solref}/{@code solimp} validation, damping-ratio bounds,
 * time-constant stability floors, and fail-closed rejection of NaN or non-positive stiffness and
 * damping parameters across YAPS contact and configuration APIs.
 */
final class YapsSoftContactSolrefBoundsTest {

  /** YAPS 500 Hz arena substep used to tune field and game-piece contact materials. */
  private static final double ARENA_TIMESTEP_SECONDS = 0.002;

  /** MuJoCo solver stability floor: {@code timeconst >= 2 * timestep}. */
  private static final double ARENA_MIN_STABLE_TIME_CONSTANT_SECONDS = 2.0 * ARENA_TIMESTEP_SECONDS;

  private static final Pattern SOLREF_ATTR = Pattern.compile("solref(?:limit)?=\"([^\"]+)\"");
  private static final Pattern SOLIMP_ATTR = Pattern.compile("solimp(?:limit)?=\"([^\"]+)\"");
  private static final Pattern TIMESTEP_ATTR = Pattern.compile("timestep=\"([^\"]+)\"");

  private static final List<SurfaceMaterial> BUILT_IN_MATERIALS =
      List.of(
          SurfaceMaterial.FRC_CARPET,
          SurfaceMaterial.POLYCARBONATE,
          SurfaceMaterial.ALUMINUM,
          SurfaceMaterial.HDPE,
          SurfaceMaterial.PLYWOOD_BUMP,
          SurfaceMaterial.NETTING,
          SurfaceMaterial.FOAM,
          SurfaceMaterial.FUEL_FOAM);

  private static double[] parseVector(final String formatted, final int expectedLength) {
    String[] tokens = formatted.trim().split("\\s+", -1);
    assertEquals(expectedLength, tokens.length, "Unexpected token count in '" + formatted + "'");
    double[] values = new double[expectedLength];
    for (int i = 0; i < expectedLength; i++) {
      values[i] = Double.parseDouble(tokens[i]);
      assertTrue(Double.isFinite(values[i]), "Non-finite token in '" + formatted + "'");
    }
    return values;
  }

  private static void assertValidSolrefAndSolimpInMjcf(
      final String mjcf, final double minStableTimeConstantSeconds) {
    Matcher solrefMatcher = SOLREF_ATTR.matcher(mjcf);
    int solrefMatches = 0;
    while (solrefMatcher.find()) {
      solrefMatches++;
      double[] solref = parseVector(solrefMatcher.group(1), 2);
      assertTrue(
          solref[0] >= minStableTimeConstantSeconds - 1.0e-12,
          "solref timeconst "
              + solref[0]
              + " below 2*dt stability limit "
              + minStableTimeConstantSeconds
              + " in "
              + solrefMatcher.group(0));
      assertTrue(
          solref[1] > 0.0, "solref damping ratio must be positive in " + solrefMatcher.group(0));
    }
    assertTrue(solrefMatches > 0, "Expected at least one solref attribute in MJCF");

    Matcher solimpMatcher = SOLIMP_ATTR.matcher(mjcf);
    int solimpMatches = 0;
    while (solimpMatcher.find()) {
      solimpMatches++;
      double[] solimp = parseVector(solimpMatcher.group(1), 3);
      assertTrue(
          solimp[0] > 0.0 && solimp[0] < 1.0,
          "solimp dmin out of (0, 1) in " + solimpMatcher.group(0));
      assertTrue(
          solimp[1] >= solimp[0] && solimp[1] < 1.0,
          "solimp dmax out of [dmin, 1) in " + solimpMatcher.group(0));
      assertTrue(solimp[2] > 0.0, "solimp width must be positive in " + solimpMatcher.group(0));
    }
    assertTrue(solimpMatches > 0, "Expected at least one solimp attribute in MJCF");
  }

  @Test
  void solrefAndSolimpAcceptValidUnderdampedCriticalAndOverdampedRegimes() {
    SurfaceMaterial underdamped = new SurfaceMaterial("bouncy", 0.5, 0.01, 0.002, 0.025, 0.25);
    assertEquals(0.9, underdamped.minImpedance(), 0.0);
    assertEquals(0.95, underdamped.maxImpedance(), 0.0);
    assertEquals(0.001, underdamped.impedanceWidthMeters(), 0.0);
    assertEquals("0.025000 0.250000", underdamped.solref());
    assertEquals("0.900000 0.950000 0.001000", underdamped.solimp());

    SurfaceMaterial criticallyDamped =
        new SurfaceMaterial("critical", 0.0, 0.0, 0.0, 0.004, 1.0, 0.95, 0.95, 0.001);
    assertEquals("0.004000 1.000000", criticallyDamped.solref());
    assertEquals("0.950000 0.950000 0.001000", criticallyDamped.solimp());

    SurfaceMaterial overdamped =
        new SurfaceMaterial("overdamped", 1.1, 0.02, 0.005, 0.012, 2.5, 0.80, 0.999, 0.002);
    assertEquals(2.5, overdamped.contactDampingRatio(), 0.0);
    assertEquals(0.999, overdamped.maxImpedance(), 0.0);
    assertTrue(
        FieldMaterialPreset.contactAttributes(overdamped).startsWith("priority=\"1\" friction=\""),
        FieldMaterialPreset.contactAttributes(overdamped));

    double nearOne = Math.nextDown(1.0);
    SurfaceMaterial maxDoubleImpedance =
        new SurfaceMaterial("near_one", 0.5, 0.01, 0.002, 0.012, 1.0, 0.80, nearOne, 0.001);
    assertEquals(nearOne, maxDoubleImpedance.maxImpedance(), 0.0);

    String mjcf =
        MjcfSceneBuilder.named("soft_contact_regimes")
            .withFieldBoundary(
                new FieldBoundarySpec(16.54, 8.21, 0.51, underdamped, criticallyDamped))
            .withFreeSphere("ball", 0.0, 0.0, 0.1, 0.075, 0.2155, overdamped)
            .build();
    assertTrue(mjcf.contains("solref=\"" + underdamped.solref() + "\""), mjcf);
    assertTrue(mjcf.contains("solref=\"" + criticallyDamped.solref() + "\""), mjcf);
    assertTrue(mjcf.contains("solref=\"" + overdamped.solref() + "\""), mjcf);
    assertValidSolrefAndSolimpInMjcf(mjcf, ARENA_MIN_STABLE_TIME_CONSTANT_SECONDS);
  }

  @ParameterizedTest
  @ValueSource(
      doubles = {
        0.0,
        -0.0,
        -0.001,
        -1.0,
        Double.NaN,
        Double.POSITIVE_INFINITY,
        Double.NEGATIVE_INFINITY
      })
  void solrefRejectsNonPositiveAndNonFiniteTimeConstants(final double invalidTimeConstant) {
    assertThrows(
        IllegalArgumentException.class,
        () -> new SurfaceMaterial("bad_tau", 0.5, 0.01, 0.002, invalidTimeConstant, 1.0));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new SurfaceMaterial(
                "bad_tau_full", 0.5, 0.01, 0.002, invalidTimeConstant, 1.0, 0.9, 0.95, 0.001));
  }

  @ParameterizedTest
  @ValueSource(
      doubles = {
        0.0,
        -0.0,
        -0.1,
        -1.0,
        Double.NaN,
        Double.POSITIVE_INFINITY,
        Double.NEGATIVE_INFINITY
      })
  void solrefRejectsNonPositiveAndNonFiniteDampingRatios(final double invalidDampingRatio) {
    assertThrows(
        IllegalArgumentException.class,
        () -> new SurfaceMaterial("bad_zeta", 0.5, 0.01, 0.002, 0.02, invalidDampingRatio));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new SurfaceMaterial(
                "bad_zeta_full", 0.5, 0.01, 0.002, 0.02, invalidDampingRatio, 0.9, 0.95, 0.001));
  }

  @Test
  void solimpRejectsInvalidImpedanceBoundsAndNonPositiveWidth() {
    double[] invalidMinImpedance = {
      0.0, -0.0, -0.2, 1.0, 1.5, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
    };
    for (double minImp : invalidMinImpedance) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new SurfaceMaterial("bad_dmin", 0.5, 0.01, 0.002, 0.02, 0.5, minImp, 0.95, 0.001),
          "Expected rejection for minImpedance=" + minImp);
    }

    double[] invalidMaxImpedance = {
      0.0, -0.1, 0.899999, 1.0, 1.01, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
    };
    for (double maxImp : invalidMaxImpedance) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new SurfaceMaterial("bad_dmax", 0.5, 0.01, 0.002, 0.02, 0.5, 0.9, maxImp, 0.001),
          "Expected rejection for maxImpedance=" + maxImp);
    }

    double[] invalidWidth = {
      0.0, -0.0, -0.001, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
    };
    for (double width : invalidWidth) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new SurfaceMaterial("bad_width", 0.5, 0.01, 0.002, 0.02, 0.5, 0.9, 0.95, width),
          "Expected rejection for impedanceWidthMeters=" + width);
    }

    double[] invalidFriction = {
      -1.0e-6, -1.0, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
    };
    for (double friction : invalidFriction) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new SurfaceMaterial("bad_slide", friction, 0.01, 0.002, 0.02, 0.5));
      assertThrows(
          IllegalArgumentException.class,
          () -> new SurfaceMaterial("bad_torsion", 0.5, friction, 0.002, 0.02, 0.5));
      assertThrows(
          IllegalArgumentException.class,
          () -> new SurfaceMaterial("bad_roll", 0.5, 0.01, friction, 0.02, 0.5));
      assertThrows(
          IllegalArgumentException.class,
          () -> SurfaceMaterial.FRC_CARPET.withSlidingFriction(friction));
    }

    assertThrows(
        IllegalArgumentException.class,
        () -> new SurfaceMaterial("   ", 0.5, 0.01, 0.002, 0.02, 0.5));
  }

  @Test
  void builtInSurfaceMaterialsAndFieldPresetsSatisfyDampingAndStabilityBounds() {
    for (SurfaceMaterial material : BUILT_IN_MATERIALS) {
      double[] solref = parseVector(material.solref(), 2);
      double[] solimp = parseVector(material.solimp(), 3);

      assertEquals(material.contactTimeConstantSeconds(), solref[0], 1.0e-6, material.name());
      assertEquals(material.contactDampingRatio(), solref[1], 1.0e-6, material.name());
      assertEquals(material.minImpedance(), solimp[0], 1.0e-6, material.name());
      assertEquals(material.maxImpedance(), solimp[1], 1.0e-6, material.name());
      assertEquals(material.impedanceWidthMeters(), solimp[2], 1.0e-6, material.name());

      assertTrue(
          material.contactTimeConstantSeconds() >= ARENA_MIN_STABLE_TIME_CONSTANT_SECONDS,
          material.name()
              + " time constant "
              + material.contactTimeConstantSeconds()
              + " below 2*dt arena stability floor");
      assertTrue(
          material.contactDampingRatio() > 0.0 && material.contactDampingRatio() <= 1.0,
          material.name() + " damping ratio out of (0, 1]: " + material.contactDampingRatio());
      assertTrue(
          material.minImpedance() > 0.0
              && material.maxImpedance() >= material.minImpedance()
              && material.maxImpedance() < 1.0,
          material.name() + " impedance bounds invalid");
      assertTrue(
          material.impedanceWidthMeters() > 0.0, material.name() + " impedance width non-positive");
    }

    // Energy-absorbing materials must carry higher damping ratios than elastic field surfaces.
    assertTrue(
        SurfaceMaterial.NETTING.contactDampingRatio()
            > SurfaceMaterial.FUEL_FOAM.contactDampingRatio());
    assertTrue(
        SurfaceMaterial.FUEL_FOAM.contactDampingRatio()
            > SurfaceMaterial.FRC_CARPET.contactDampingRatio());
    assertTrue(
        SurfaceMaterial.FOAM.contactDampingRatio()
            > SurfaceMaterial.FUEL_FOAM.contactDampingRatio());

    for (FieldMaterialPreset preset : FieldMaterialPreset.values()) {
      assertEquals(preset.surface().solref(), preset.solref());
      assertEquals(preset.surface().solimp(), preset.solimp());
      assertTrue(preset.contactAttributes().contains("solref=\"" + preset.solref() + "\""));
      assertTrue(preset.contactAttributes().contains("solimp=\"" + preset.solimp() + "\""));
    }
  }

  @Test
  void stiffnessScalingFollowsInverseSquareRootLawAndFailsClosedOnUnderflowOrOverflow() {
    SurfaceMaterial base = SurfaceMaterial.FUEL_FOAM;
    for (double scale : new double[] {0.25, 1.0, 1.10, 4.0}) {
      SurfaceMaterial scaled = base.withStiffnessScale(scale);
      double expectedTau = base.contactTimeConstantSeconds() / Math.sqrt(scale);
      assertEquals(expectedTau, scaled.contactTimeConstantSeconds(), 1.0e-12);
      // Contact stiffness k scales with 1 / tau^2.
      double stiffnessRatio =
          Math.pow(base.contactTimeConstantSeconds() / scaled.contactTimeConstantSeconds(), 2.0);
      assertEquals(scale, stiffnessRatio, 1.0e-12);
      assertEquals(base.contactDampingRatio(), scaled.contactDampingRatio(), 0.0);
      assertEquals(base.minImpedance(), scaled.minImpedance(), 0.0);
      assertEquals(base.maxImpedance(), scaled.maxImpedance(), 0.0);
      assertEquals(base.impedanceWidthMeters(), scaled.impedanceWidthMeters(), 0.0);
    }

    GamePieceVariationSpec aging = GamePieceVariationSpec.foamBallProductionAndAging();
    assertTrue(
        SurfaceMaterial.FUEL_FOAM
                .withStiffnessScale(aging.maxStiffnessScale())
                .contactTimeConstantSeconds()
            >= ARENA_MIN_STABLE_TIME_CONSTANT_SECONDS);
    assertTrue(
        SurfaceMaterial.FRC_CARPET
                .withStiffnessScale(aging.maxStiffnessScale())
                .contactTimeConstantSeconds()
            >= ARENA_MIN_STABLE_TIME_CONSTANT_SECONDS);

    SurfaceMaterial smallestPositiveTau =
        new SurfaceMaterial("min_tau", 0.5, 0.01, 0.002, Double.MIN_VALUE, 1.0);
    assertThrows(IllegalArgumentException.class, () -> smallestPositiveTau.withStiffnessScale(4.0));

    SurfaceMaterial hugeTau = new SurfaceMaterial("huge_tau", 0.5, 0.01, 0.002, 1.0e300, 1.0);
    assertThrows(IllegalArgumentException.class, () -> hugeTau.withStiffnessScale(1.0e-100));
  }

  @Test
  void generatedMjcfScenesRespectTwiceTimestepStabilityFloorAndValidImpedance() {
    String sceneMjcf =
        MjcfSceneBuilder.named("stability_scene")
            .withFieldBoundary(FieldBoundarySpec.STANDARD_FRC)
            .withFreeSphere("fuel", 0.0, 0.0, 0.5, 0.075, 0.2155, SurfaceMaterial.FUEL_FOAM)
            .withCascadingElevator(
                new CascadingElevatorSpec("lift", 0.0, 0.0, 0.2, 3.0, 2.0, 0.8, 1.5, 2.0))
            .build();
    assertValidSolrefAndSolimpInMjcf(sceneMjcf, ARENA_MIN_STABLE_TIME_CONSTANT_SECONDS);

    ArenaFieldConfig fieldConfig =
        new ArenaFieldConfig(
            16.54,
            8.07,
            new ArenaFieldConfig.PerimeterConfig(
                2.13, 0.51, 45_000.0, 2_400.0, 0.035, FieldMaterialPreset.POLYCARBONATE),
            List.of(
                new ArenaFieldConfig.FieldRamp(
                    "bump", 4.62, 2.38, 1.12, 1.85, 0.165, FieldMaterialPreset.HDPE)),
            List.of(
                new ArenaFieldConfig.ScoringFunnel(
                    "hub",
                    AllianceColor.BLUE,
                    4.62,
                    4.035,
                    1.83,
                    1.25,
                    0.54,
                    0.28,
                    35.0,
                    1.8,
                    FieldMaterialPreset.POLYCARBONATE,
                    new ArenaFieldConfig.FunnelBase(1.16, 1.08, 12.0))),
            List.of(
                new ArenaFieldConfig.BackstopNet(
                    "hub_net",
                    5.22,
                    4.035,
                    2.35,
                    1.24,
                    1.04,
                    12.0,
                    1.2,
                    FieldMaterialPreset.NETTING)));
    assertValidSolrefAndSolimpInMjcf(fieldConfig.toMjcf(), ARENA_MIN_STABLE_TIME_CONSTANT_SECONDS);

    String deformableMjcf =
        DeformableGamePieceMjcfBuilder.create()
            .withMaterialPreset(FoamMaterialPreset.FUEL_SPHERE)
            .withGeometry(0.075, 0.50)
            .withGridResolution(3)
            .buildMjcf();
    Matcher timestepMatcher = TIMESTEP_ATTR.matcher(deformableMjcf);
    assertTrue(timestepMatcher.find(), "Expected timestep attribute in deformable MJCF");
    double deformableTimestep = Double.parseDouble(timestepMatcher.group(1));
    assertValidSolrefAndSolimpInMjcf(deformableMjcf, 2.0 * deformableTimestep);
  }

  @Test
  void physicsKernelConfigEnforcesSubstepTimeBounds() {
    PhysicsKernelConfig defaults = new PhysicsKernelConfig();
    assertDoesNotThrow(() -> defaults.withSubstepSeconds(1.0e-5));
    assertDoesNotThrow(() -> defaults.withSubstepSeconds(0.02));

    double[] invalidSubsteps = {
      0.0,
      -0.0,
      -0.001,
      9.99e-6,
      0.0201,
      Double.NaN,
      Double.POSITIVE_INFINITY,
      Double.NEGATIVE_INFINITY
    };
    for (double dt : invalidSubsteps) {
      assertThrows(
          IllegalArgumentException.class,
          () -> defaults.withSubstepSeconds(dt),
          "Expected rejection for substepSeconds=" + dt);
    }
  }

  @ParameterizedTest
  @ValueSource(
      doubles = {0.0, -0.0, -0.5, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
  void stiffnessScaleAndGamePieceVariationRejectNonPositiveAndNonFiniteValues(
      final double invalidScale) {
    assertThrows(
        IllegalArgumentException.class,
        () -> SurfaceMaterial.FUEL_FOAM.withStiffnessScale(invalidScale));
    assertThrows(
        IllegalArgumentException.class,
        () -> new GamePieceVariationSpec(1.0, 1.0, invalidScale, 1.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> new GamePieceVariationSpec(1.0, 1.0, 1.0, invalidScale));
    assertThrows(
        IllegalArgumentException.class, () -> new GamePieceVariationSpec(1.0, 1.0, 1.2, 1.1));
  }

  @ParameterizedTest
  @ValueSource(
      doubles = {0.0, -0.0, -100.0, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
  void huntCrossleyContactPresetRejectsInvalidStiffnessDampingSpeedAndRestitution(
      final double invalidPositive) {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new GamePieceContactPreset("bad_stiffness", invalidPositive, 1.5, 0.5, 3.0, 0.6, 0.5));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new GamePieceContactPreset(
                "bad_impact_speed", 50_000.0, 1.5, 0.5, invalidPositive, 0.6, 0.5));

    double[] invalidRestitutions = {
      -0.01, 1.01, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY
    };
    for (double restitution : invalidRestitutions) {
      assertThrows(
          IllegalArgumentException.class,
          () ->
              new GamePieceContactPreset(
                  "bad_restitution", 50_000.0, 1.5, restitution, 3.0, 0.6, 0.5));
    }

    HuntCrossleyContactModel model =
        new HuntCrossleyContactModel(GamePieceContactPreset.FUEL_SPHERE);
    for (double nonFinite :
        new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
      assertThrows(
          IllegalArgumentException.class, () -> model.computeContactForce(nonFinite, 1.0, 0.0));
      assertThrows(
          IllegalArgumentException.class, () -> model.computeContactForce(0.01, nonFinite, 0.0));
      assertThrows(
          IllegalArgumentException.class, () -> model.computeContactForce(0.01, 1.0, nonFinite));
    }

    for (GamePieceContactPreset preset :
        List.of(
            GamePieceContactPreset.FOAM_RING,
            GamePieceContactPreset.URETHANE_SPHERE,
            GamePieceContactPreset.FUEL_SPHERE,
            GamePieceContactPreset.RIGID_POLYMER_TUBE)) {
      assertTrue(
          Double.isFinite(preset.stiffnessNewtonsPerMeterPowN())
              && preset.stiffnessNewtonsPerMeterPowN() > 0.0);
      assertTrue(
          Double.isFinite(preset.dampingFactorSecondsPerMeter())
              && preset.dampingFactorSecondsPerMeter() >= 0.0);
    }
  }

  @ParameterizedTest
  @ValueSource(
      doubles = {-1.0, -1.0e-9, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
  void compliantFieldAndMechanismConfigsRejectNegativeAndNonFiniteStiffnessOrDamping(
      final double invalidNonNegative) {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ArenaFieldConfig.PerimeterConfig(
                2.13, 0.51, invalidNonNegative, 2_400.0, 0.035, FieldMaterialPreset.POLYCARBONATE));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ArenaFieldConfig.PerimeterConfig(
                2.13,
                0.51,
                45_000.0,
                invalidNonNegative,
                0.035,
                FieldMaterialPreset.POLYCARBONATE));

    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ArenaFieldConfig.ScoringFunnel(
                "hub",
                AllianceColor.BLUE,
                4.62,
                4.0,
                1.83,
                1.25,
                0.54,
                0.28,
                invalidNonNegative,
                1.8,
                FieldMaterialPreset.POLYCARBONATE,
                null));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ArenaFieldConfig.ScoringFunnel(
                "hub",
                AllianceColor.BLUE,
                4.62,
                4.0,
                1.83,
                1.25,
                0.54,
                0.28,
                35.0,
                invalidNonNegative,
                FieldMaterialPreset.POLYCARBONATE,
                null));

    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ArenaFieldConfig.BackstopNet(
                "net",
                5.0,
                4.0,
                2.3,
                1.2,
                1.0,
                invalidNonNegative,
                1.2,
                FieldMaterialPreset.NETTING));
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ArenaFieldConfig.BackstopNet(
                "net",
                5.0,
                4.0,
                2.3,
                1.2,
                1.0,
                12.0,
                invalidNonNegative,
                FieldMaterialPreset.NETTING));

    assertThrows(
        IllegalArgumentException.class,
        () ->
            new CascadingElevatorSpec(
                "lift", 0.0, 0.0, 0.2, 3.0, 2.0, 0.8, 1.5, invalidNonNegative));
    assertThrows(
        IllegalArgumentException.class,
        () -> new ArticulatedArmSpec("arm", 0.0, 0.0, 1.0, 2.0, 0.8, 0.05, invalidNonNegative));

    // Zero stiffness/damping is explicitly allowed for passive or undamped joints.
    assertDoesNotThrow(
        () ->
            new ArenaFieldConfig.PerimeterConfig(
                2.13, 0.51, 0.0, 0.0, 0.035, FieldMaterialPreset.POLYCARBONATE));
    assertDoesNotThrow(
        () -> new CascadingElevatorSpec("lift", 0.0, 0.0, 0.2, 3.0, 2.0, 0.8, 1.5, 0.0));
    assertDoesNotThrow(() -> new ArticulatedArmSpec("arm", 0.0, 0.0, 1.0, 2.0, 0.8, 0.05, 0.0));
  }

  @ParameterizedTest
  @ValueSource(
      doubles = {0.0, -0.0, -10.0, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY})
  void compliantRollerAndClimberCableRejectNonPositiveStiffnessAndInvalidDamping(
      final double invalidPositive) {
    assertThrows(
        IllegalArgumentException.class,
        () -> new CompliantIntakeRollerModel(0.0254, 0.18, invalidPositive, 0.85, 60.0));
    assertThrows(
        IllegalArgumentException.class,
        () -> new CompliantIntakeRollerModel(0.0254, 0.18, 2_500.0, 0.85, invalidPositive));
    assertThrows(
        IllegalArgumentException.class,
        () -> new UnilateralClimberCableModel(invalidPositive, 40.0, 0.02, 2_500.0));

    if (invalidPositive != 0.0) {
      assertThrows(
          IllegalArgumentException.class,
          () -> new UnilateralClimberCableModel(120_000.0, invalidPositive, 0.02, 2_500.0));
    }
    assertDoesNotThrow(() -> new UnilateralClimberCableModel(120_000.0, 0.0, 0.02, 2_500.0));
  }
}
