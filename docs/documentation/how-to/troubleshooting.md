# Troubleshooting

Quick fixes for the most common YAPS build, runtime, and AdvantageScope v27 visualization issues.

* **`IllegalArgumentException: Cannot open library` on Windows**: `yaps_native.dll` depends on `mujoco.dll` in the same folder. When passing `-Dyaps.native.library=...\yaps_native.dll` to a custom test runner, prepend that folder to `PATH` so Windows resolves `mujoco.dll` (GradleRIO's vendordep extractor handles this automatically during `./gradlew simulateJava`).
* **Java 25 FFM restricted method warning or error**: Pass `--enable-native-access=ALL-UNNAMED` to your simulation `JavaExec` or `Test` JVM arguments.
* **AdvantageScope v27 shows no pose when dragging a `double[]` topic**: AdvantageScope v27 removed legacy numeric-array pose dragging. Use [`YapsAdvantageScopeTelemetry`](../../api-reference/runtime-and-adapters.md), which publishes native WPILib `Pose3d.struct` and `Pose3d[].struct` topics.
* **AdvantageScope v27 shows a "Very large log file" popup on full matches**: Configure `.withBlueOriginCompact(7)` (or `.withCenterOriginCompact(7)`) on `YapsAdvantageScopeTelemetry` so 504-ball arrays log every 7th tick (`140 ms`), keeping a 160-second `.wpilog` around `71 MiB` (`< 75 MiB`).
* **Robot or game pieces appear shifted by half a field**: Match your topic frame to the selected AdvantageScope field. Prior-season fields (such as 2026 REBUILT) use Blue-origin NWU (`RobotPoseBlueOrigin`, `NpcRobotPosesBlueOrigin`, `GamePiecesBlueOrigin`), while WPILib 2027 Evergreen fields use Center/Red (`RobotPose`, `RobotPoses`, `GamePieces`).
* **Robot sits 15 cm too high in AdvantageScope**: `YapsWorldSnapshot` reports chassis wheel-center height (`0.150 m` on flat carpet). `YapsAdvantageScopeTelemetry` automatically subtracts the `0.150 m` wheel-bottom offset so CAD models rest flush on `z = 0.0`.
* **Spotless or Checkstyle failed in CI**: Run `gradle spotlessApply spotlessCheck checkstyleMain checkstyleTest` before committing, mark parameters `final`, and avoid trailing version numbers in permanent class names.
