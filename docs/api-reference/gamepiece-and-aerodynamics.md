# Game pieces and aerodynamics

## `yaps.core.gamepiece`

* **`GamePieceContactPreset`**: Viscoelastic presets `FOAM_RING`, `URETHANE_SPHERE`, and `RIGID_POLYMER_TUBE`.
* **`HuntCrossleyContactModel`**: Unilateral nonlinear normal force (`computeContactForce(...)`) with zero tensile adhesion and Stribeck-regularized friction.
* **`CompliantIntakeRollerModel`**: Evaluates gap compression, tangential pull-in drive force, and shaft reaction torque (`evaluate(...)`).
* **`UnilateralClimberCableModel`**: Tension-only climber winch cable (`evaluate(...)`) with zero compressive force when slack.

## `yaps.core.aerodynamics`

* **`MorrisonDragModel`**: All-Reynolds sphere drag correlation (`reynoldsNumber(...)` and `sphereDragCoefficient(reynoldsNumber)`).
* **`ProjectileAerodynamicsPreset`**: `FOAM_SPHERE` and `LIGHTWEIGHT_HOLLOW_SPHERE` presets with buoyancy and spherical added mass helpers.
* **`ProjectileAerodynamicsModel`**: 3D aerodynamic force evaluator (`evaluate(...)`) and 4th-order Runge-Kutta flight integrator (`stepRk4(...)`).
* **`AerodynamicVector`**: Immutable 3D vector in right-handed NWU coordinates (`add`, `scale`, `cross`, `magnitude`).
