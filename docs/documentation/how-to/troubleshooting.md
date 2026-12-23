# Troubleshooting

Quick fixes for the most common YAPS build, runtime, and AdvantageScope v27 visualization issues.

* **`IllegalArgumentException: Cannot open library` on Windows**: Start the simulation with `./gradlew simulateJava` or **WPILib: Simulate Robot Code**. GradleRIO then finds `yaps_native.dll` and the `mujoco.dll` it needs.
* **`YAPS runs WITHOUT MuJoCo` in the console**: `SimWorld` did not find the native library, so nothing collides. Start with `./gradlew simulateJava` or **WPILib: Simulate Robot Code**. Outside a robot project, set `-Dyaps.native.library=<path>`.
* **Java 25 FFM restricted method warning or error**: Pass `--enable-native-access=ALL-UNNAMED` to your simulation `JavaExec` or `Test` JVM arguments.
* **AdvantageScope v27 shows no pose when dragging a `double[]` topic**: AdvantageScope v27 removed legacy numeric-array pose dragging. Use [`YapsAdvantageScopeTelemetry`](../../api-reference/runtime-and-adapters.md), which publishes native WPILib `Pose3d.struct` and `Pose3d[].struct` topics.
* **AdvantageScope v27 shows a "Very large log file" popup on full matches**: Configure `.withBlueOriginCompact(7)` (or `.withCenterOriginCompact(7)`) on `YapsAdvantageScopeTelemetry` so 504-ball arrays log every 7th tick (`140 ms`), keeping a 160-second `.wpilog` around `71 MiB` (`< 75 MiB`).
* **Robot or game pieces appear shifted by half a field**: Match your topic frame to the selected AdvantageScope field. Prior-season fields (such as 2026 REBUILT) use Blue-origin NWU (`RobotPoseBlueOrigin`, `NpcRobotPosesBlueOrigin`, `GamePiecesBlueOrigin`), while WPILib 2027 Evergreen fields use Center/Red (`RobotPose`, `RobotPoses`, `GamePieces`).
* **Robot sits 15 cm too high in AdvantageScope**: `YapsWorldSnapshot` reports the robot origin, which is `0.150 m` above flat carpet for the built-in chassis. `publish(...)` and `publishArena(...)` subtract that height from robot poses for you. `toBlueOriginPose3d(...)` and `toCenterOriginPose3d(...)` do not, so subtract `snapshot.robotOriginHeightMeters()` from `z` if you publish those yourself.

## For YAPS contributors

You only need these if you build YAPS from source. Robot projects that use `YAPS.json` can skip them.

* **`NoClassDefFoundError` for `us/hebi/quickbuf`, `org/ejml` or `com/fasterxml` in a project without GradleRIO**: The WPILib Java libraries do not list what they depend on. Add the `wpimath-runtime` libraries from `gradle/libs.versions.toml` to your build.
* **`Cannot open library` with your own native build on Windows**: `yaps_native.dll` needs `mujoco.dll`. If you pass `-Dyaps.native.library=...\yaps_native.dll` to a test runner, add the folder that holds `mujoco.dll` to `PATH` first.
* **Spotless or Checkstyle failed in CI**: Run `./gradlew spotlessApply spotlessCheck checkstyleMain checkstyleTest` before you commit. Mark parameters `final`, give them descriptive names, and leave version numbers out of class names.
* **The docs and vendordep check failed in CI**: Run `sh scripts/check-docs-and-vendordep.sh` from the repository root. It prints the file and line of each problem.
