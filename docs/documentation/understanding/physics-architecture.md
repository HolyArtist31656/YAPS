# Physics architecture and verification

YAPS separates its native rigid-body solver, Java 25 FFM bridge, FRC domain physics, and season field packs so teams get realistic 3D simulation without slow or flaky tests.

![YAPS layered physics architecture diagram](../.gitbook/assets/yaps-architecture-diagram.png)

## Core design layers

* **Native kernel (`yaps-native`)**: Wraps MuJoCo 4.1.0 behind a flat C99 ABI for Featherstone reduced-coordinate joints, tendons, and elliptic friction cones across Linux x64, Linux ARM64, Windows x64, and macOS Universal2.
* **Java 25 FFM bridge (`yaps.core.nativebridge`)**: Uses persistent off-heap `MemorySegment` buffers with one batched native call per tick so 1 kHz loops avoid GC pauses.
* **FRC domain models (`yaps.core.*`)**: Adds swerve LuGre tire grip, 2-RC Peukert battery sag, FOC motor thermal heating, CAN FD bus timing, Hunt-Crossley game-piece contact, 3D aerodynamics, and 3D sensors.
* **Season field SPI (`yaps.spi`)**: Discovers competition arenas via Java `ServiceLoader` so each season ships cleanly as a separate pack.

## Five-tier verification pyramid

Every pull request runs automated checks across all five tiers plus six governance gates (`Spotless`, `Checkstyle`, `Error Prone`, `NullAway`, `ArchUnit`, `clang-tidy`, `cppcheck`, and `Javadoc`).

![YAPS five-tier physics verification pyramid from analytical kinematics up to sim-to-real RMSE parity](../.gitbook/assets/verification-pyramid-diagram.png)
