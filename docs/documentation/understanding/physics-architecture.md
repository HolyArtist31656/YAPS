# Physics architecture and verification

YAPS separates its physics core, native FFM bridge, and season field packs so teams get realistic 3D mechanics without slow or flaky tests.

## Core design layers

* **Native kernel (`yaps-native`)**: Wraps MuJoCo 4.1.0 behind a flat C99 ABI for reduced-coordinate Featherstone dynamics, tendons, and elliptic friction cones.
* **Java 25 FFM bridge (`yaps.core.nativebridge`)**: Calls `yaps-native` with persistent off-heap `MemorySegment` buffers to avoid garbage-collection pauses on 1 kHz physics loops.
* **Modular domain models (`yaps.core.*`)**: Models swerve tire-carpet traction, 2-RC Peukert battery sag, FOC motor heating, CAN FD timing, Hunt-Crossley game-piece contact, 3D aerodynamics, and 3D sensors.
* **Season field SPI (`yaps.spi`)**: Loads field geometry via Java `ServiceLoader` so each new game ships as a drop-in pack.

## Five-tier verification pyramid

* **Tier 1 (Analytical kinematics)**: Verifies free-fall trajectories, analytic carpet settling, and exact formulas.
* **Tier 2 (Conservation and convergence)**: Checks RK4 energy conservation and step-size halving convergence.
* **Tier 3 (Throughput)**: Confirms multi-piece 1 kHz headless stepping runs far faster than real time.
* **Tier 4 (Full-match determinism)**: Hashes a 150-second, 7,500-tick match into a bit-exact SHA-256 digest.
* **Tier 5 (Sim-to-real parity)**: Scores simulated traces against logged hardware telemetry using RMSE and peak-error thresholds.
