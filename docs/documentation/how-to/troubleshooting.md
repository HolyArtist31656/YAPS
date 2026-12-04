# Troubleshooting

Common setup and runtime issues in YAPS, and how to fix each one.

* **Native library fails to load**: Verify `-Dyaps.native.library` points to `libyaps_native.so` (Linux), `libyaps_native.dylib` (macOS), or `yaps_native.dll` (Windows), and confirm MuJoCo 4.1.0 is on your library path.
* **Java 25 FFM access denied**: Add `--enable-native-access=ALL-UNNAMED` to your Gradle test or robot simulation JVM flags.
* **Spotless formatting failure**: Run `gradle spotlessApply` inside your Codespace or dev machine before committing.
* **Checkstyle FinalParameters or TypeName error**: Mark method and constructor parameters `final`, and keep permanent class names free of trailing digits or version suffixes.
* **AdvantageScope robot looks mirrored**: Use `AdvantageScopePoseBridge.toCenterOrigin(...)` or `toRedAllianceFrame(...)` to match your AdvantageScope origin setting.
