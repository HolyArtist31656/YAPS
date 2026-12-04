// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yaps.core.gamepiece;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** Unit verification tests for Hunt-Crossley contact, intake rollers, and unilateral cables. */
final class GamePiecePhysicsTest {

  @Test
  void huntCrossleyEnforcesZeroAdhesionAndRestitutionDissipation() {
    HuntCrossleyContactModel model = new HuntCrossleyContactModel(GamePieceContactPreset.FOAM_RING);

    HuntCrossleyContactModel.ContactForce separated = model.computeContactForce(0.0, 2.0, 1.0);
    assertEquals(0.0, separated.normalForceNewtons(), 1.0e-12);
    assertEquals(0.0, separated.tangentialFrictionNewtons(), 1.0e-12);

    HuntCrossleyContactModel.ContactForce compressing = model.computeContactForce(0.01, 2.5, 0.5);
    HuntCrossleyContactModel.ContactForce rebounding = model.computeContactForce(0.01, -2.5, 0.5);
    assertTrue(compressing.normalForceNewtons() > compressing.elasticForceNewtons());
    assertTrue(rebounding.normalForceNewtons() < compressing.normalForceNewtons());
    assertTrue(rebounding.normalForceNewtons() >= 0.0);
    assertTrue(compressing.tangentialFrictionNewtons() < 0.0);

    HuntCrossleyContactModel.ContactForce fastSeparation =
        model.computeContactForce(0.01, -20.0, 0.0);
    assertEquals(0.0, fastSeparation.normalForceNewtons(), 1.0e-12);
  }

  @Test
  void intakeRollerGeneratesPullInTractionAndOpposingShaftTorque() {
    CompliantIntakeRollerModel roller =
        new CompliantIntakeRollerModel(0.0254, 0.18, 2_500.0, 0.85, 60.0);

    CompliantIntakeRollerModel.RollerContactResult disengaged = roller.evaluate(0.16, 120.0, 0.0);
    assertFalse(disengaged.engaged());
    assertEquals(0.0, disengaged.tangentialDriveForceNewtons(), 1.0e-12);
    assertEquals(0.0, disengaged.rollerReactionTorqueNewtonMeters(), 1.0e-12);

    CompliantIntakeRollerModel.RollerContactResult engaged = roller.evaluate(0.24, 150.0, 0.5);
    assertTrue(engaged.engaged());
    assertTrue(engaged.normalCompressionForceNewtons() > 100.0);
    assertTrue(engaged.tangentialDriveForceNewtons() > 0.0);
    assertTrue(engaged.rollerReactionTorqueNewtonMeters() < 0.0);
    assertEquals(
        -engaged.tangentialDriveForceNewtons() * 0.0254,
        engaged.rollerReactionTorqueNewtonMeters(),
        1.0e-9);
  }

  @Test
  void unilateralCableProducesZeroCompressionWhenSlackAndPositiveTensionWhenTaut() {
    UnilateralClimberCableModel cable =
        new UnilateralClimberCableModel(120_000.0, 40.0, 0.02, 2_500.0);

    UnilateralClimberCableModel.CableTensionResult slack = cable.evaluate(0.80, 0.72, -0.5);
    assertFalse(slack.taut());
    assertEquals(0.0, slack.tensionNewtons(), 1.0e-12);
    assertEquals(0.0, slack.drumTorqueNewtonMeters(), 1.0e-12);

    UnilateralClimberCableModel.CableTensionResult taut = cable.evaluate(0.80, 0.805, 0.1);
    assertTrue(taut.taut());
    assertEquals(604.0, taut.tensionNewtons(), 1.0e-6);
    assertEquals(604.0 * 0.02, taut.drumTorqueNewtonMeters(), 1.0e-9);
  }
}
