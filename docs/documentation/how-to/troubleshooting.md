# Troubleshooting

Quick fixes for the most common YAPS build, runtime, and visualization errors.

* **UnsatisfiedLinkError loading `yaps_native`**: Verify `-Dyaps.native.library` points to `libyaps_native.so` (Linux), `libyaps_native.dylib` (macOS), or `yaps_native.dll` (Windows), and confirm MuJoCo 4.1.0 is installed.
* **Java 25 FFM restricted method error**: Pass `--enable-native-access=ALL-UNNAMED` to your JVM arguments.
* **Spotless format check failed**: Run `gradle spotlessApply` inside your Codespace or dev machine before committing.
* **Checkstyle FinalParameters or TypeName error**: Mark method and constructor parameters `final`, and keep permanent class names free of trailing digits or version suffixes.
* **clang-tidy or cppcheck failed in CI**: Run `clang-tidy -p yaps-native/build` and `cppcheck --error-exitcode=1` locally inside your Codespace first.
* **AdvantageScope robot looks mirrored or off-center**: Call `AdvantageScopePoseBridge.toCenterOrigin(...)` or `toRedAllianceFrame(...)` to match your AdvantageScope origin setting.
