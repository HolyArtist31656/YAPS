# Sensors and field SPI

## `yaps.core.sensors`

* **`BodyFrameImuPreset`**: `PIGEON_TWO`, `NAVX_MXP`, and `SYSTEMCORE_IMU` noise presets.
* **`BodyFrameImuModel`**: True 3D quaternion gravity projection with deterministic seeded noise and gyro bias random walk. `sample(...)` takes world-frame acceleration and body-frame angular velocity; `sampleWorldMotion(...)` takes both in the world frame.
* **`AprilTagCameraModel`**: Brown-Conrady radial/tangential distortion, motion-blur rejection, and range-dependent covariance (`LIMELIGHT_FOUR`, `PHOTON_GLOBAL_SHUTTER`). **Standalone:** `YapsWorld` does not run this model.
* **`RaycastTimeOfFlightModel`**: 3D slab-intersection AABB raycast for CANrange and LiDAR (`castAgainstBox(...)`). **Standalone:** `YapsWorld` does not run this model.
* **`VisualInertialOdometryModel`**: QuestNav-style distance drift, shock tracking dropout, and `relocalize()`. **Standalone:** `YapsWorld` does not run this model.
* **`AdvantageScopePoseBridge`**: `toCenterOrigin(...)`, `toRedAllianceFrame(...)`, and 7-element `toDoubleArray()` serialization.

## `yaps.spi` and `yaps.core.field`

A **season field pack** describes the field of one game. YAPS finds packs with Java's `ServiceLoader`. Select one with [`SimWorldConfig.withSeasonField(...)`](sim-world.md#simworldconfig), or write one with [this guide](../documentation/how-to/kickoff-field-pack.md).

### Installed packs

* **`"rebuilt"`**: The 2026 field, from `yaps.fieldpack.rebuilt.RebuiltSeasonFieldProvider`. See [`RebuiltField`](scene-and-compliant-arena.md#rebuiltfield).
* **`"standard-frc-arena"`**: The default, from `StandardArenaFieldProvider`. Open carpet, `16.54 m` by `8.21 m`, with four rigid walls. Its manifest also lists two pillars. Worlds do not load them, so that older simulations keep their results.

### `SeasonFieldProvider`

* **`seasonIdentifier()`**: Name of the pack.
* **`manifest()`**: Size, carpet and obstacles.
* **`mjcfFieldFragment()`**: More MJCF elements, or an empty string. They go into the `<worldbody>` of the world as they are, so leave out any wrapper. Angles are in degrees.

### `ArenaFieldProvider`

A `SeasonFieldProvider` in `yaps.core.field` for fields with parts that bend or score.

* **`arenaField()`** (`ArenaFieldConfig`): [Bending walls, ramps, funnels and nets](scene-and-compliant-arena.md).
* **`gamePieceRadius()`** / **`gamePieceMass()`** (`Optional`): The game piece of the season. Empty by default.

### `SeasonFieldManifest`

* **`fieldLengthMeters()`** / **`fieldWidthMeters()`**: Size of the field.
* **`carpetFrictionCoefficient()`**: Friction of the carpet.
* **`obstacles()`** (`List<FieldObstacle>`): Boxes that robots and game pieces collide with.
* **`aprilTagCount()`** / **`collisionAssetDigest()`**: Information for your own code. They do not change the simulation.

### `FieldObstacle`

* **`FieldObstacle.standingOnCarpet(String name, double centerXMeters, double centerYMeters, double halfExtentXMeters, double halfExtentYMeters, double heightMeters)`**: A box on the floor. The half extents are half its size along X and Y.
* **`new FieldObstacle(name, centerXMeters, centerYMeters, centerZMeters, halfExtentXMeters, halfExtentYMeters, halfExtentZMeters)`**: A box at any height.

MuJoCo gets positions and sizes rounded to `1 mm`.

### `SeasonFieldRegistry`

* **`discover()`**: Finds all installed packs.
* **`availableIdentifiers()`** / **`findByIdentifier(String)`**: Their names, or one of them.
