# Sensors and field SPI

## `yaps.core.sensors`

* **`BodyFrameImuPreset`**: `PIGEON_TWO`, `NAVX_MXP`, and `SYSTEMCORE_IMU` noise presets.
* **`BodyFrameImuModel`**: True 3D quaternion gravity projection with deterministic seeded noise and gyro bias random walk. `sample(...)` takes world-frame acceleration and body-frame angular velocity; `sampleWorldMotion(...)` takes both in the world frame.
* **`AprilTagCameraModel`**: Brown-Conrady radial/tangential distortion, motion-blur rejection, and range-dependent covariance (`LIMELIGHT_FOUR`, `PHOTON_GLOBAL_SHUTTER`). **Standalone:** `YapsWorld` does not run this model.
* **`RaycastTimeOfFlightModel`**: 3D slab-intersection AABB raycast for CANrange and LiDAR (`castAgainstBox(...)`). **Standalone:** `YapsWorld` does not run this model.
* **`VisualInertialOdometryModel`**: QuestNav-style distance drift, shock tracking dropout, and `relocalize()`. **Standalone:** `YapsWorld` does not run this model.
* **`AdvantageScopePoseBridge`**: `toCenterOrigin(...)`, `toRedAllianceFrame(...)`, and 7-element `toDoubleArray()` serialization.

## `yaps.spi` and `yaps.core.field`

`YapsWorld` uses only the field length, field width and carpet friction of a field pack. It does not load obstacles, MJCF fragments or `.colbin` files yet.

* **`SeasonFieldProvider`**: `ServiceLoader` SPI returning `seasonIdentifier()`, `manifest()`, and `mjcfFieldFragment()`.
* **`SeasonFieldManifest`**: Immutable field dimensions, carpet friction, AprilTag count, collision asset SHA-256 digest, and static obstacles.
* **`SeasonFieldRegistry`**: Discovers installed field packs via `SeasonFieldRegistry.discover()`.
* **`StandardArenaFieldProvider`**: Built-in generic 16.54 m by 8.21 m arena pack, and the default. The REBUILT carpet is narrower: [`ArenaFieldSpec.rebuilt2026Default(...)`](scene-and-compliant-arena.md) uses 8.07 m.
