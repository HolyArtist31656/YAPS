# Physics architecture and verification

YAPS separates its native rigid-body solver, Java 25 FFM bridge, FRC domain physics, and compliant arena builders so teams get realistic 3D simulation without flaky tests or GC pauses.

![YAPS layered physics architecture diagram](../.gitbook/assets/yaps-architecture-diagram.png)

## Core design layers

* **Native kernel (`yaps-native`)**: Wraps [MuJoCo 4.1.0](https://github.com/google-deepmind/mujoco/releases) behind a flat C99 ABI (`yaps_physics_abi.h`) across Linux x64, Linux ARM64, Windows x64, and macOS Universal. Multi-body arenas (`nbody > 16`) attach an auto-sized `mju_threadpool` (`clamp(cores / 2, 1, 8)`). The solver uses `Euler` integration with `24` sparse Newton iterations.
* **Step rates**: MuJoCo steps at `1 kHz` (`0.001 s`) in worlds without game pieces, such as a single robot from `YapsWorld.create(...)`. It steps at `500 Hz` (`0.002 s`) in `createArena(...)` worlds with game pieces. The motor, battery, tire and IMU models of the primary robot run at `1 kHz` in both.
* **Out-of-band teleport safety & contact conditioning**: Island sleeping remains disabled so out-of-band `qpos`/`qvel` game-piece launches, parks (`z = +50.05 m`), and odometry teleports (`yaps_world_set_body_pose`, `yaps_world_set_body_velocity`) never inject stale wake impulses. Rolling damping (`priority="1" condim="6"`) lives on the analytic `carpet` plane while ball-to-ball piles stay `condim="3"`.
* **Wheel forces**: Robot contacts have no friction (`condim="1"`), because `YapsWorld` computes the tire force itself. Each wheel gets its share of the robot weight, a friction ellipse and a motor limit. Its force acts where the wheel touches the carpet, so braking pitches the robot forward. A wheel more than 25 mm above the carpet or ramp has no grip.
* **Java 25 FFM bridge (`yaps.core.nativebridge`)**: Uses persistent off-heap `MemorySegment` buffers (`NativePhysicsBridge`) so native calls create no Java objects. The 1 kHz loop in `YapsWorld` creates one object per substep, the published IMU sample.
* **FRC domain & compliant scene models (`yaps.core.*`)**: Couples swerve tire friction, rotor back-EMF, stator/supply current caps, 2-RC Peukert battery sag, `ArenaFieldConfig` flexing polycarbonate walls/hexagonal funnels/backstop nets, `ArticulatedMechanismMjcfBuilder` spatial pulley tendons, and `DeformableGamePieceMjcfBuilder` `flexcomp` foam meshes.
* **WPILib 2027 adapters (`yaps.adapters.wpilib`)**: Bridges vendor motor sim states, a cache of immutable WPILib `Measure` values (`YapsMeasureAdapter`, which creates a new one only when a value changes), and `Pose3d.struct` NT4 publishers that lower robot poses to the floor (`YapsAdvantageScopeTelemetry`).

## Models that `YapsWorld` does not run

These classes work on their own. `YapsWorld` never steps them, so configuring one does not change a running world. Create it in your own code, give it inputs each loop and use the result.

* **Drivetrain and electrical**: `DynamicLugreTireModel` and `ThermalCircuitBreaker`. The world uses `AnisotropicFrictionCircleTireModel` for its tires and has no breaker that can trip.
* **Game pieces and climbing**: `HuntCrossleyContactModel`, `CompliantIntakeRollerModel` and `UnilateralClimberCableModel`. Contacts in the world come from MuJoCo.
* **Sensors**: `RaycastTimeOfFlightModel`, `AprilTagCameraModel` and `VisualInertialOdometryModel`. The IMU is the only sensor the world simulates.

## Why the solver settings stay at the defaults

MuJoCo also has an elliptic friction cone, geometric friction mixing and the `implicitfast` integrator. We timed each one with 6 robots and 504 FUEL balls. All passed the physics tests.

* **Elliptic cone with `impratio="10"`**: Not used. The median 20 ms tick took about 1.7 to 13 times longer.
* **`implicitfast`**: Not used. The median tick took about 25 to 60% longer.
* **Geometric friction mixing**: Not used. It changed nothing, because `priority` already decides every contact between different materials.

## Five-tier verification pyramid

Every pull request runs automated checks across all five physics tiers plus nine governance gates: `Spotless`, `Checkstyle`, `Error Prone`, `NullAway`, `ArchUnit`, `Javadoc`, `clang-tidy`, `cppcheck`, and the docs and vendordep check (`scripts/check-docs-and-vendordep.sh`).

![YAPS five-tier physics verification pyramid from analytical kinematics up to sim-to-real RMSE parity](../.gitbook/assets/verification-pyramid-diagram.png)
