# Physics architecture and verification

YAPS separates its native rigid-body solver, Java 25 FFM bridge, FRC domain physics, and compliant arena builders so teams get realistic 3D simulation without flaky tests or GC pauses.

![YAPS layered physics architecture diagram](../.gitbook/assets/yaps-architecture-diagram.png)

## Core design layers

* **Native kernel (`yaps-native`)**: Wraps [MuJoCo 4.1.0](https://github.com/google-deepmind/mujoco/releases) behind a flat C99 ABI (`yaps_physics_abi.h`) across Linux x64, Linux ARM64, Windows x64, and macOS Universal. Multi-body arenas (`nbody > 16`) attach an auto-sized `mju_threadpool` (`clamp(cores / 2, 1, 8)`) and step at `500 Hz` (`0.002 s`) using `Euler` integration with `24` sparse Newton iterations.
* **Out-of-band teleport safety & contact conditioning**: Island sleeping remains disabled so out-of-band `qpos`/`qvel` game-piece launches, parks (`z = +49.85 m`), and odometry teleports (`yaps_world_set_body_pose`, `yaps_world_set_body_velocity`) never inject stale wake impulses. Rolling damping (`priority="1" condim="6"`) lives on the analytic `carpet` plane while ball-to-ball piles stay `condim="3"`, and ground-contact gating scales chassis drive wrenches smoothly when pitched over 3D Bump ramps.
* **Java 25 FFM bridge (`yaps.core.nativebridge`)**: Uses persistent off-heap `MemorySegment` buffers (`NativePhysicsBridge`) so 500 Hz to 1 kHz stepping allocates zero heap objects per tick.
* **FRC domain & compliant scene models (`yaps.core.*`)**: Couples swerve tire friction, rotor back-EMF, stator/supply current caps, 2-RC Peukert battery sag, `ArenaFieldSpec` flexing polycarbonate walls/hexagonal funnels/backstop nets, `ArticulatedMechanismMjcfBuilder` spatial pulley tendons, and `DeformableGamePieceMjcfBuilder` `flexcomp` foam meshes.
* **WPILib 2027 adapters (`yaps.adapters.wpilib`)**: Bridges vendor motor sim states, zero-GC WPILib `MutableMeasure` views (`YapsMeasureAdapter`), and floor-aligned `Pose3d.struct` NT4 publishers (`YapsAdvantageScopeTelemetry`).

## Five-tier verification pyramid

Every pull request runs automated checks across all five physics tiers plus six governance gates (`Spotless`, `Checkstyle`, `Error Prone`, `NullAway`, `ArchUnit`, `clang-tidy`, `cppcheck`, and `Javadoc`).

![YAPS five-tier physics verification pyramid from analytical kinematics up to sim-to-real RMSE parity](../.gitbook/assets/verification-pyramid-diagram.png)
