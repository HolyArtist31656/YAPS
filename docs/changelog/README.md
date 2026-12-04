# YAPS Changelog

Complete build and verification record across Phases 0 through 6 on `HolyArtist31656/YAPS`.

## Post-Roadmap Runtime, Adapters & Docs

* **PR #24 (`v0.2.0`)**: Added GitHub Pages Maven publishing (`https://holyartist31656.github.io/YAPS/maven/releases/`).
* **PR #23**: Added 4 FRC perimeter walls to `YapsWorld` and traction-limited `setHolonomicDriveTarget(vx, vy, omega)`.
* **PR #22**: Added Gradle `maven-publish` plugin across `yaps-spi`, `yaps-core`, and `yaps-adapters`.
* **PR #21 (`v0.1.1`)**: Added `yaps_world_set_body_wrench` (C99 ABI + MuJoCo `xfrc_applied`) and closed-loop swerve drive coupling verified at 134.9x realtime with bit-exact 150s SHA-256 determinism.
* **PR #20**: Documented `YapsWorld`, `YapsWorldSnapshot`, `yaps-adapters`, and `vendordep/YAPS.json` across GitBook Documentation, API Reference, and Changelog.
* **PR #19**: Added the `yaps-adapters` Gradle module (`WpilibMotorControllerAdapter`, `WpilibSwerveSimBridge`, `YapsNativeLoader`), registered `yaps-adapters` in `vendordep/YAPS.json`, and enabled MuJoCo 4.1.0 + `clang-tidy`/`cppcheck` in `.devcontainer/post-create.sh`.
* **PR #18**: Added unified `yaps.core.runtime.YapsWorld` and `YapsWorldSnapshot` facade wiring live MuJoCo 4.1.0 FFM, electrical, aerodynamics, and sensor telemetry (41/41 tests, 6/6 CI green).
* **PR #17**: Upgraded GitBook site to 4 spaces (`home`, `documentation`, `api-reference`, `changelog`) with phone-first formatting and 5 dark-theme physics diagrams.

## Phase 6: Docs, Templates, Codespace & Native Static Analysis

* **PR #16 (Gate G-05)**: Added `.clang-tidy`, `cppcheck`, and Python `field-baker` determinism tests to CI (6/6 CI jobs green, 11/11 gates complete).
* **PR #13 to PR #15**: Added `sshd` to `.devcontainer` for Termux `gh cs ssh` and configured GitBook Site Sync (`docs/gitbook-docs.yaml`).
* **PR #12 (M6.1, Gate G-06)**: Added Diataxis GitBook docs, 5 starter templates under `examples/`, 48-hour Kickoff runbook, and GitHub Codespaces `.devcontainer`.

## Phase 5: Fluent Config & Tier 4/5 Verification

* **PR #11 (M5.1, M5.2, Gates V-04 & V-05)**: Added YAMS-style `RobotSimulationConfig.Builder`, `DrivetrainVendorProfile`, 150-second `MatchReplayVerifier` SHA-256 gate, and `TelemetryParityEvaluator` RMSE parity harness.

## Phase 4: Field CAD Pipeline & Season Field SPI

* **PR #10 (M4.1, M4.2)**: Added deterministic Python `tools/field-baker` CLI, `SeasonFieldManifest`, `SeasonFieldProvider` SPI, `StandardArenaFieldProvider`, and `SeasonFieldRegistry`.

## Phase 3: Game Pieces, Aerodynamics & 3D Sensors

* **PR #9 (M3.3)**: Added `BodyFrameImuModel`, `AprilTagCameraModel`, `RaycastTimeOfFlightModel`, `VisualInertialOdometryModel`, and `AdvantageScopePoseBridge`.
* **PR #8 (M3.1, M3.2)**: Added `HuntCrossleyContactModel`, `CompliantIntakeRollerModel`, `UnilateralClimberCableModel`, `MorrisonDragModel`, and `ProjectileAerodynamicsModel`.

## Phase 2: Drivetrain, Electrical & Deterministic Bus

* **PR #7 (M2.3)**: Added `DeterministicCanBus`, `SubstepSimulationScheduler`, and `HardwareSimulationAdapter` SPI.
* **PR #6 (M2.2)**: Added 2-RC Peukert `LeadAcidBatteryModel`, `WireGauge`, SAE J553 `ThermalCircuitBreaker`, and `BrushlessMotorThermalModel`.
* **PR #5 (M2.1)**: Added `SwerveWheelPreset`, `AnisotropicFrictionCircleTireModel`, `DynamicLugreTireModel`, and `WeightTransferModel`.

## Phases 0 & 1: Governance, Java 25 FFM & Live MuJoCo 4.1.0

* **PR #3 & PR #4 (M1.1 to M1.3, Gates V-01 to V-03)**: Linked MuJoCo 4.1.0 across 4 OS runners, added `MjcfSceneBuilder`, analytical kinematics, energy conservation, convergence, and 1 kHz throughput tests.
* **PR #1 & PR #2 (M0.2, M0.3, Gates G-01 to G-04)**: Configured Java 25, Gradle 9.4.1, Spotless, Checkstyle, Error Prone, NullAway, ArchUnit, Javadoc, and the zero-GC `NativePhysicsBridge`.
