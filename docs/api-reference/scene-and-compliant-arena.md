# Scene, mechanisms, and compliant arena

Compliant competition field specifications, calibrated surface material presets, and multi-body mechanism MJCF builders in `yaps.core.scene`.

## `yaps.core.scene.ArenaFieldSpec`

Immutable `record` defining compliant field boundaries, driveable 3D Bump ramps, flexing hexagonal polycarbonate Hub funnels, and Hub backstop nets passed into [`YapsWorld.createArena(...)`](runtime-and-adapters.md).

* **`ArenaFieldSpec(PerimeterSpec perimeter, List<BumpRamp> ramps, List<HubFunnel> funnels)`**: Top-level compliant field specification.
* **`rebuilt2026Default(double fieldLengthMeters, double fieldWidthMeters)`** (`ArenaFieldSpec`): Builds the official `16.54 m x 8.07 m` compliant field with 6 flexing perimeter/alliance wall segments (`<= 35 mm` peak deflection), 4 driveable 16.4-degree 3D Bump ramps, 2 hexagonal 6-panel polycarbonate Hub funnels with open scoring throats and 12-degree lower decks, and 2 compliant Hub backstop nets. A width above `8.07 m` is reduced to `8.07 m`, so its walls sit inside the generic `8.21 m` arena of [`StandardArenaFieldProvider`](sensors-and-field-spi.md).
* **`appendMjcfElements(StringBuilder xml, ArenaFieldSpec spec, double fieldLengthMeters, double fieldWidthMeters)`** (`void`): Appends compliant field bodies, joints, and contact pairs to an MJCF scene buffer.

### Nested records

* **`PerimeterSpec(double allianceWallHeightM, double sideWallHeightM, double stiffnessNPerM, double dampingNsPerM, double maxFlexM, FieldMaterialPreset material)`**: Spring-damper outward-flexing polycarbonate wall parameters (`45 kN/m`, `2400 Ns/m`, `0.035 m` max travel in `rebuilt2026Default`).
* **`BumpRamp(String name, double xCenter, double yCenter, double lengthX, double widthY, double crestHeightM, FieldMaterialPreset material)`**: Double-sided 3D ramp with normal-offset sloped slabs for clean bumper and wheel climb.
* **`HubFunnel(String name, String alliance, double xCenter, double yCenter, double rimHeightM, double throatHeightM, double topRadiusM, double throatRadiusM, double stiffnessNmPerRad, double dampingNmsPerRad, FieldMaterialPreset material)`**: Six-panel hexagonal upper polycarbonate funnel and lower Hub base definition. `alliance` is `"BLUE"` or `"RED"`, in upper case. Used by both MJCF generation and `YapsWorld.pollFunnelCaptures(...)`.

## `yaps.core.scene.FieldMaterialPreset`

Calibrated MuJoCo contact `friction`, `solref`, and `solimp` presets for competition field surfaces:

* **`POLYCARBONATE`**: Perimeter glazing and hexagonal Hub funnel panels.
* **`HDPE`**: Plastic bumpers and slick chute liners.
* **`ALUMINUM`**: Rigid structural framing and tower posts.
* **`PLYWOOD_BUMP`**: Coated ramp and stage decking (`BumpRamp` surfaces).
* **`FRC_CARPET`**: Shaw Neyland II competition carpet.
* **`NETTING`**: Hub backstop mesh. The contact is stiff so fast shots cannot pass through it, and the net gives way at its hinge.

Each preset exposes **`friction()`**, **`solref()`**, and **`solimp()`** (`String`) formatted directly for MJCF `<geom>` attributes. **`contactAttributes()`** returns all of them together with `priority="1"`, so the field surface decides how a ball bounces off it.

**`surface()`** returns the `SurfaceMaterial` behind the preset. Every contact number lives in `SurfaceMaterial`, and `MjcfSceneBuilder` reads the same values.

## `yaps.core.scene.ArticulatedMechanismMjcfBuilder`

Fluent builder producing reduced-coordinate MuJoCo 4.1.0 MJCF XML for articulated robot superstructures with elliptic swerve contact cones and spatial pulley tendons.

* **`create()`** (`ArticulatedMechanismMjcfBuilder`): Starts a new multi-body robot MJCF builder.
* **`withChassis(double massKg, double trackMeters, double wheelRadius)`**: Configures the floating 6-DoF chassis base and corner wheel geometry.
* **`withEllipticSwerveModules(double frictionCoeff)`**: Enables MuJoCo elliptic friction cones across all four swerve contact geoms.
* **`withTendonElevator(double maxHeightMeters, double stageMassKg, double carriageMassKg, double armature)`**: Adds a 2-stage linear slide elevator coupled through a `<spatial>` pulley-idler tendon and reflected rotor `armature`.
* **`withTurret(double massKg, double minRad, double maxRad, double armature)`**: Adds a bounded yaw hinge turret with rotor `armature`.
* **`withPivotingArm(double massKg, double lengthMeters, double minRad, double maxRad, double armature)`**: Adds a gravity-loaded pitching arm joint with hard range limits and rotor `armature`.
* **`buildMjcf()`** (`String`): Emits the complete, self-contained `<mujoco>` XML string ready for `NativePhysicsBridge.loadMjcf(...)`.
