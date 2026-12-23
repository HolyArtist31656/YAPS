# Game pieces and aerodynamics

Analytical contact models and MuJoCo 4.1.0 `flexcomp` deformable builders in `yaps.core.gamepiece`, plus 3D spinning flight models in `yaps.core.aerodynamics`.

## `yaps.core.gamepiece`

* **`GamePieceContactPreset`**: Viscoelastic contact presets `FOAM_RING`, `URETHANE_SPHERE`, `RIGID_POLYMER_TUBE`, and `FUEL_SPHERE` (the 2026 REBUILT ball).
* **`GamePieceVariationSpec`**: Seeded ball-to-ball spread of mass and stiffness for arena game pieces. See [below](#gamepiecevariationspec).
* **`HuntCrossleyContactModel`**: Unilateral nonlinear normal force (`computeContactForce(...)`) with zero tensile adhesion and Stribeck-regularized friction. **Standalone:** `YapsWorld` does not run this model.
* **`CompliantIntakeRollerModel`**: Evaluates gap compression, tangential pull-in drive force, and shaft reaction torque (`evaluate(...)`). **Standalone:** `YapsWorld` does not run this model.
* **`UnilateralClimberCableModel`**: Tension-only climber winch cable (`evaluate(...)`) with zero compressive force when slack. **Standalone:** `YapsWorld` does not run this model.

### `GamePieceVariationSpec`

Immutable `record` that scales the mass and contact stiffness of each arena ball. Pass it to [`RobotSimulationConfig.Builder.withGamePieceVariation(...)`](config-and-verification.md). YAPS samples it once, when the world is created, from the deterministic seed.

* **`GamePieceVariationSpec(double minMassScale, double maxMassScale, double minStiffnessScale, double maxStiffnessScale)`**: Uniform ranges, as multiples of the nominal ball.
* **`none()`** (`GamePieceVariationSpec`): Every ball is nominal. This is the default.
* **`foamBallProductionAndAging()`** (`GamePieceVariationSpec`): Spread measured on the 2026 FUEL ball, from `0.203 kg` to `0.227 kg` (when the nominal mass is `0.2155 kg`) and `1.00` to `1.10` times the nominal stiffness. The deprecated `rebuiltProductionAndAging()` returns the same.
* **`isNone()`** (`boolean`): Returns `true` when every scale is exactly `1`.
* **`sample(int count, long seed)`** (`List<Sample>`): Returns the `massScale()` and `stiffnessScale()` of each ball. The same seed always gives the same list.

Stiffness variation applies where a ball touches the carpet or another ball. Walls, ramps, and nets respond the same way to every ball.

### `DeformableGamePieceMjcfBuilder`

Fluent builder producing MuJoCo 4.1.0 `<flexcomp type="grid">` discrete-elasticity MJCF XML for soft foam game-piece compression tests.

* **`create()`** (`DeformableGamePieceMjcfBuilder`): Starts a deformable game-piece MJCF builder.
* **`withMaterialPreset(FoamMaterialPreset preset)`**: Applies calibrated `youngsModulusPa()`, `poissonRatio()`, `damping()`, and `massKg()` parameters from `FoamMaterialPreset`. Use `FUEL_SPHERE` for the 2026 ball.
* **`withGeometry(double radiusMeters, double dropHeightMeters)`**: Sets the game-piece bounding radius and initial spawn Z height.
* **`withGridResolution(int count)`**: Sets the per-axis discrete vertex count for `<flexcomp>`.
* **`buildMjcf()`** (`String`): Emits a complete `<mujoco>` XML model ready for `NativePhysicsBridge.loadMjcf(...)`.

## `yaps.core.aerodynamics`

* **`MorrisonDragModel`**: All-Reynolds sphere drag correlation (`reynoldsNumber(...)` and `sphereDragCoefficient(reynoldsNumber)`).
* **`ProjectileAerodynamicsPreset`**: `FUEL_SPHERE` (`0.2155 kg`, `0.150 m` diameter, drag coefficient `0.47`), `FOAM_SPHERE`, and `LIGHTWEIGHT_HOLLOW_SPHERE` presets with buoyancy and spherical added mass helpers.
* **`ProjectileAerodynamicsModel`**: 3D aerodynamic force evaluator (`evaluate(...)`) and 4th-order Runge-Kutta flight integrator (`stepRk4(...)`).
* **`AerodynamicVector`**: Immutable 3D vector in right-handed NWU coordinates (`add`, `scale`, `cross`, `magnitude`).
