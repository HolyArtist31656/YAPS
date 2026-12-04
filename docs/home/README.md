# Yet Another Physics Simulator (YAPS)

YAPS is an open-source, deterministic 3D physics engine built for FIRST Robotics Competition teams running SystemCore and Java 25.

It wraps [MuJoCo 4.1.0](https://github.com/google-deepmind/mujoco/releases) behind a zero-GC Java 25 Foreign Function & Memory (FFM) bridge, then layers FRC-specific tire, battery, motor, game-piece, aerodynamic, and sensor physics on top.

![YAPS layered physics architecture connecting robot code, yaps-core domain models, Java 25 FFM bridge, MuJoCo 4.1.0 native kernel, and AdvantageScope telemetry](.gitbook/assets/yaps-architecture-diagram.png)

## Why teams use YAPS

* **Real 3D mechanics**: Reduced-coordinate Featherstone joints, cascading elevator tendons, and elliptic friction cones instead of 2D approximations.
* **True electrical and thermal realism**: 2-RC Peukert lead-acid battery sag, wire resistance drops, SAE J553 thermal breakers, and FOC brushless motor heating.
* **Saturating 3D ballistics**: Morrison all-Reynolds sphere drag, Nathan saturating Magnus lift, spin decay, buoyancy, and spherical added mass.
* **48-hour Kickoff field packs**: Drop in a new competition field via Java `ServiceLoader` and the deterministic Python `field-baker` CLI without touching `yaps-core`.
* **Bit-exact CI replay**: Every 150-second match run hashes into a deterministic SHA-256 digest so physics bugs never hide behind flaky runs.

## Explore the site

* **Documentation**: Step-by-step tutorials, 48-hour Kickoff field baking, sim-to-real parity, and troubleshooting.
* **API Reference**: Every YAPS package, preset, builder method, and record signature organized for quick phone lookup.
* **Changelog**: Complete milestone history across Phases 0 through 6 and all 11 verification and governance gates.
