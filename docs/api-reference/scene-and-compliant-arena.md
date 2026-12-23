# Scene, mechanisms, and compliant arena

Field parts that bend or score in `yaps.core.field`, the 2026 field in `yaps.fieldpack.rebuilt`, and surface materials and mechanism builders in `yaps.core.scene`.

## `ArenaFieldConfig`

`yaps.core.field.ArenaFieldConfig` describes bending walls, ramps, scoring funnels and nets. It fits the game of any season. Pass it to [`SimWorldConfig.withField(...)`](sim-world.md#simworldconfig), or return it from an [`ArenaFieldProvider`](sensors-and-field-spi.md#arenafieldprovider).

All positions are in meters from the blue origin. Every record checks its values and throws an `IllegalArgumentException` that names the wrong one.

* **`new ArenaFieldConfig(fieldLengthMeters, fieldWidthMeters, perimeter, ramps, funnels, backstopNets)`**: `perimeter` may be `null`. The world then has four rigid walls.
* **`toMjcf()`** (`String`): The parts as MJCF elements. `SimWorld` calls it for you.

### `PerimeterConfig`

Four walls that robots can push outward.

* **`allianceWallHeightMeters`** / **`sideWallHeightMeters`**: Heights of the walls.
* **`stiffnessNewtonsPerMeter`** / **`dampingNewtonSecondsPerMeter`**: How hard they push back.
* **`maxDeflectionMeters`**: Farthest a wall may move. It reaches a stop at 75 percent of this, and hard hits push it a little past the stop.
* **`material`**: Surface of the walls, a `FieldMaterialPreset`.

### `FieldRamp`

A ramp that rises along X to a crest in its middle and falls again. Wheels keep their grip on it.

* **`name`**, **`centerXMeters`**, **`centerYMeters`**: Name and middle of the ramp.
* **`lengthXMeters`** / **`widthYMeters`**: Size on the carpet, up and down together.
* **`crestHeightMeters`** / **`material`**: Height and surface.

Robots grip only on the carpet and on `FieldRamp` objects. A slope made of an obstacle or an MJCF element lifts the wheels, and they lose traction.

### `ScoringFunnel`

Six panels that bend, around an open throat. A game piece that drops into the throat counts for the `alliance` in `pollScored()`.

* **`name`**, **`alliance`** (`AllianceColor`), **`centerXMeters`**, **`centerYMeters`**: Name, owner and middle.
* **`rimHeightMeters`** / **`throatHeightMeters`**: Heights of the upper and lower edge.
* **`topRadiusMeters`** / **`throatRadiusMeters`**: Distance from the middle to a panel at these edges.
* **`stiffnessNewtonMetersPerRadian`** / **`dampingNewtonMeterSecondsPerRadian`** / **`material`**: How the panels bend, and their surface.
* **`base`**: A `FunnelBase(widthMeters, heightMeters, deckTiltDegrees)` below the funnel, or `null` for open space.

### `BackstopNet`

An upright net across the X direction that swings when it is hit. It has a `name`, a center, `widthYMeters`, `heightMeters`, a stiffness, a damping and a `material`.

## `RebuiltField`

`yaps.fieldpack.rebuilt.RebuiltField` holds the 2026 field. For the whole field, use `withSeasonField("rebuilt")` instead of these parts:

* **`createConfig()`** (`ArenaFieldConfig`): The `16.54 m` by `8.07 m` field with bending walls, four 16.4-degree Bumps, two Hub funnels and the nets behind them.
* **`defaultObstacles()`** (`List<FieldObstacle>`): The Tower of each alliance as a solid box.
* **`FUEL_RADIUS`** (`0.075 m`) / **`FUEL_MASS`** (`0.2155 kg`): Size and mass of a FUEL ball.
* **`FIELD_ID`** / **`FIELD_LENGTH`** / **`FIELD_WIDTH`**: `"rebuilt"` and the size of the field.

## `ArenaFieldSpec`

**Deprecated.** `yaps.core.scene.ArenaFieldSpec` keeps working and gives the same results. Use `ArenaFieldConfig` in new code.

* **`rebuilt2026Default(double fieldLengthMeters, double fieldWidthMeters)`**: The same field as `RebuiltField.createConfig()`. A width above `8.07 m` is reduced to `8.07 m`.
* **`toFieldConfig(double fieldLengthMeters, double fieldWidthMeters)`** (`ArenaFieldConfig`): Converts it.
* **`PerimeterSpec`**, **`BumpRamp`**, **`HubFunnel`**: Now `PerimeterConfig`, `FieldRamp` and `ScoringFunnel`. The alliance of a `HubFunnel` is the text `"BLUE"` or `"RED"`.

## `yaps.core.scene.FieldMaterialPreset`

Calibrated MuJoCo contact `friction`, `solref`, and `solimp` presets for competition field surfaces:

* **`POLYCARBONATE`**: Perimeter glazing and hexagonal Hub funnel panels.
* **`HDPE`**: Plastic bumpers and slick chute liners.
* **`ALUMINUM`**: Rigid structural framing and tower posts.
* **`PLYWOOD_BUMP`**: Coated ramp and stage decking (for `FieldRamp`).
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
