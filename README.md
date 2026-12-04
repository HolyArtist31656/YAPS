# YAPS — Yet Another Physics Simulator

A community-first, deterministic, hyper-realistic 3D physics simulation engine for FIRST Robotics Competition (FRC) targeting WPILib 2027 (Java 25, SystemCore, Commands v3) and designed for eventual integration into [Yet Another Software Suite (YASS)](https://github.com/Yet-Another-Software-Suite).

## Architecture Overview

- **Primary Physics Kernel:** MuJoCo 4.1.0 (Apache-2.0) behind a flat C99 ABI (`yaps-native`) so the Java engine remains decoupled from any single solver.
- **JVM Interop:** Java 25 Foreign Function & Memory (FFM) API (`java.lang.foreign`) over persistent off-heap `MemorySegment` buffers with zero per-tick GC allocations.
- **Visualization:** Headless deterministic core streaming WPILib 2027 Center/Red `Pose3d` structs and `.wpilog` files to AdvantageScope 2027.
- **Season Modularity:** Timeless `yaps-core` separated from data-driven Season Field Packages loaded via Java `ServiceLoader` (`yaps-spi`).
- **Zero SystemCore Bloat:** Native desktop binaries (`windowsx86-64`, `osxuniversal`, `linuxx86-64`, `linuxarm64`) are declared in `vendordep/YAPS.json` with `linuxsystemcore` explicitly omitted.

## Module Map

- `yaps-native/` — Flat C99 ABI (`yaps_physics_abi.h`), FPU determinism guard, and MuJoCo C++ backend.
- `yaps-spi/` — Framework-agnostic `PhysicsKernelBackend` and `SeasonFieldProvider` SPI contracts.
- `yaps-core/` — Core configuration builders, FFM bridge, electrical/tire/aerodynamic models, and ArchUnit governance tests.
- `config/checkstyle/` — Automated naming hygiene (zero version/draft/year suffixes in permanent symbols).
- `vendordep/YAPS.json` — WPILib 2027 vendordep manifest.

## Quick Verification (Local)

```bash
# Build and run the native C99 ABI smoke test
cmake -S yaps-native -B yaps-native/build -G Ninja
cmake --build yaps-native/build
ctest --test-dir yaps-native/build --output-on-failure

# Run Java formatting, Checkstyle naming bans, ArchUnit boundaries, and Javadoc checks
./gradlew spotlessCheck checkstyleMain checkstyleTest test javadoc
```

## License

Licensed under **LGPL-3.0-or-later** matching YAMS. See `LICENSE`.
