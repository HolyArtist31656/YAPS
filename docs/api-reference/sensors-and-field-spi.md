# Sensors and field SPI

## `yaps.core.sensors`

* **`BodyFrameImuPreset`**: `PIGEON_TWO`, `NAVX_MXP`, and `SYSTEMCORE_IMU` noise presets.
* **`BodyFrameImuModel`**: True 3D quaternion gravity projection with deterministic seeded noise and gyro bias random walk. `sample(...)` takes world-frame acceleration and body-frame angular velocity; `sampleWorldMotion(...)` takes both in the world frame.
* **`AprilTagCameraModel`**: Brown-Conrady radial/tangential distortion, motion-blur rejection, and range-dependent covariance (`LIMELIGHT_FOUR`, `PHOTON_GLOBAL_SHUTTER`).
* **`RaycastTimeOfFlightModel`**: 3D slab-intersection AABB raycast for CANrange and LiDAR (`castAgainstBox(...)`).
* **`VisualInertialOdometryModel`**: QuestNav-style distance drift, shock tracking dropout, and `relocalize()`.
* **`AdvantageScopePoseBridge`**: `toCenterOrigin(...)`, `toRedAllianceFrame(...)`, and 7-element `toDoubleArray()` serialization.

## `yaps.spi` and `yaps.core.field`

* **`SeasonFieldProvider`**: `ServiceLoader` SPI returning `seasonIdentifier()`, `manifest()`, and `mjcfFieldFragment()`.
* **`SeasonFieldManifest`**: Immutable field dimensions, carpet friction, AprilTag count, collision asset SHA-256 digest, and static obstacles.
* **`SeasonFieldRegistry`**: Discovers installed field packs via `SeasonFieldRegistry.discover()`.
* **`StandardArenaFieldProvider`**: Built-in 16.54 m by 8.21 m competition arena pack registered in `META-INF/services`.
