# Game pieces and aerodynamics

Analytical contact models and MuJoCo 4.1.0 `flexcomp` deformable builders in `yaps.core.gamepiece`, plus 3D spinning flight models in `yaps.core.aerodynamics`.

## `yaps.core.gamepiece`

* **`GamePieceContactPreset`**: Viscoelastic contact presets `FOAM_RING`, `URETHANE_SPHERE`, and `RIGID_POLYMER_TUBE`.
* **`HuntCrossleyContactModel`**: Unilateral nonlinear normal force (`computeContactForce(...)`) with zero tensile adhesion and Stribeck-regularized friction.
* **`CompliantIntakeRollerModel`**: Evaluates gap compression, tangential pull-in drive force, and shaft reaction torque (`evaluate(...)`).
* **`UnilateralClimberCableModel`**: Tension-only climber winch cable (`evaluate(...)`) with zero compressive force when slack.

### `DeformableGamePieceMjcfBuilder`

Fluent builder producing MuJoCo 4.1.0 `<flexcomp type="grid">` discrete-elasticity MJCF XML for soft foam game-piece compression tests.

* **`create()`** (`DeformableGamePieceMjcfBuilder`): Starts a deformable game-piece MJCF builder.
* **`withMaterialPreset(FoamMaterialPreset preset)`**: Applies calibrated `youngsModulusPa()`, `poissonRatio()`, `damping()`, and `massKg()` parameters from `FoamMaterialPreset`.
* **`withGeometry(double radiusMeters, double dropHeightMeters)`**: Sets the game-piece bounding radius and initial spawn Z height.
* **`withGridResolution(int count)`**: Sets the per-axis discrete vertex count for `<flexcomp>`.
* **`buildMjcf()`** (`String`): Emits a complete `<mujoco>` XML model ready for `NativePhysicsBridge.loadMjcf(...)`.

## `yaps.core.aerodynamics`

* **`MorrisonDragModel`**: All-Reynolds sphere drag correlation (`reynoldsNumber(...)` and `sphereDragCoefficient(reynoldsNumber)`).
* **`ProjectileAerodynamicsPreset`**: `FOAM_SPHERE` and `LIGHTWEIGHT_HOLLOW_SPHERE` presets with buoyancy and spherical added mass helpers.
* **`ProjectileAerodynamicsModel`**: 3D aerodynamic force evaluator (`evaluate(...)`) and 4th-order Runge-Kutta flight integrator (`stepRk4(...)`).
* **`AerodynamicVector`**: Immutable 3D vector in right-handed NWU coordinates (`add`, `scale`, `cross`, `magnitude`).
