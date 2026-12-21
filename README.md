# YAPS: Yet Another Physics Simulator

A deterministic 3D physics simulation engine for FIRST Robotics Competition (FRC) targeting WPILib 2027 (Java 25, SystemCore, Commands v3) and built for [Yet Another Software Suite (YASS)](https://github.com/Yet-Another-Software-Suite).

## Architecture Overview

- **Primary Physics Kernel:** [MuJoCo 4.1.0](https://github.com/google-deepmind/mujoco/releases) (Apache-2.0) behind a flat C99 ABI (`yaps-native`) with an auto-sized `mju_threadpool` worker pool for 500 Hz multi-robot and 504-game-piece arenas.
- **JVM Interop:** Java 25 Foreign Function and Memory (FFM) API (`java.lang.foreign`) over persistent off-heap `MemorySegment` buffers with zero per-tick GC allocations.
- **Zero-Setup 4-OS Bundling:** Prebuilt `yaps_native` and MuJoCo 4.1.0 shared libraries (`windowsx86-64`, `osxuniversal`, `linuxx86-64`, `linuxarm64`) publish to GitHub Pages Maven via `vendordep/YAPS.json`, omitting `linuxsystemcore` so robot deploys stay lean.
- **Visualization:** Headless deterministic core streaming WPILib `Pose3d.struct` and `Pose3d[].struct` telemetry (`YapsAdvantageScopeTelemetry.withBlueOriginCompact(7)` or Center-origin) to AdvantageScope v27 and `.wpilog` files.
- **Compliant Arena and Mechanisms:** Built-in `ArenaFieldSpec` (flexing polycarbonate walls, 6-panel hexagonal Hub funnels, compliant backstop nets, and 3D Bump ramps), `ArticulatedMechanismMjcfBuilder` spatial tendons, and `DeformableGamePieceMjcfBuilder` `flexcomp` foam bodies.

## Module Map

- `yaps-native/`: Flat C99 ABI (`yaps_physics_abi.h`), FPU determinism guard, and MuJoCo 4.1.0 C++ backend.
- `yaps-spi/`: Framework-agnostic `PhysicsKernelBackend` and `SeasonFieldProvider` SPI contracts.
- `yaps-core/`: Robot and arena configuration builders, FFM bridge, electrical/tire/aerodynamic models, SysId calibration, and ArchUnit governance tests.
- `yaps-adapters/`: WPILib 2027 motor/swerve simulation bridges, `Pose3d.struct` AdvantageScope telemetry, `Measure` unit adapters, and native loader.
- `tools/field-baker/`: Deterministic Python CLI baking field JSON specs into `.colbin` collision packs and manifests.
- `vendordep/YAPS.json`: WPILib 2027 vendordep manifest pointing to `https://holyartist31656.github.io/YAPS/maven/releases`.

## Quick Verification (Local)

```bash
# Build and run the native C99 ABI smoke test
cmake -S yaps-native -B yaps-native/build -G Ninja
cmake --build yaps-native/build
ctest --test-dir yaps-native/build --output-on-failure

# Run Java formatting, Checkstyle naming bans, ArchUnit boundaries, tests, and Javadoc checks
./gradlew spotlessCheck checkstyleMain checkstyleTest test javadoc
```

## License

Licensed under **LGPL-3.0-or-later** matching YAMS. See `LICENSE`.
