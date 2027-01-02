---
description: >-
  Compile the native code against MuJoCo 4.1.0 and run the same checks as CI.
icon: hammer
---

# Build YAPS from source

You need this only to change YAPS itself. To use it in a robot project, [install the vendordep](../tutorials/getting-started.md).

## Before you start

Install Git, Java 25, CMake, Ninja and a C++ compiler. A GitHub Codespace of the repository has all of them, and MuJoCo too.

{% stepper %}
{% step %}
### Get the code and MuJoCo

Clone the repository:

```sh
git clone https://github.com/Yet-Another-Software-Suite/YAPS.git
cd YAPS
```

Download MuJoCo `4.1.0` for your system from its [release page](https://github.com/google-deepmind/mujoco/releases/tag/4.1.0), and unpack it to `third_party/mujoco`.

On macOS, open the `.dmg` and copy `mujoco.framework` into that folder.

**Check it:** On Linux and Windows, the folder `third_party/mujoco/include/mujoco` exists.

**If it does not work:** The archive contains one folder with a version number. Move its content up by one level.
{% endstep %}

{% step %}
### Build the native library

```sh
cmake -S yaps-native -B yaps-native/build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DYAPS_ENABLE_MUJOCO=ON \
  -DYAPS_MUJOCO_DIR="$PWD/third_party/mujoco"
cmake --build yaps-native/build
ctest --test-dir yaps-native/build --output-on-failure
```

**Check it:** `ctest` prints `100% tests passed`. The library is in `yaps-native/build`: `libyaps_native.so` on Linux, `libyaps_native.dylib` on macOS, or `yaps_native.dll` on Windows.

**If it does not work:** If CMake does not find MuJoCo, check that `YAPS_MUJOCO_DIR` is an absolute path. CMake remembers old values, so delete `yaps-native/build` and try again.
{% endstep %}

{% step %}
### Run the checks

```sh
./gradlew check javadoc -Dyaps.native.library="$PWD/yaps-native/build/libyaps_native.so"
sh scripts/check-docs-and-vendordep.sh
```

This compiles everything, checks the format and the style, and runs all tests, also those of the example robot. The second command checks these docs.

**Check it:** Gradle prints `BUILD SUCCESSFUL`, and the script prints `Docs and vendordep check passed`.

**If it does not work:**

* **Spotless fails**: Run `./gradlew spotlessApply`. It fixes the format.
* **Checkstyle fails**: Mark parameters `final`, give them descriptive names, and leave version numbers out of class names.
* **Tests are skipped**: They need the native library. Check the path in the first command.
* **`Cannot open library` on Windows**: Add the folder with `mujoco.dll` to your `PATH`.
{% endstep %}

{% step %}
### See your change

Run the [example robot](https://github.com/Yet-Another-Software-Suite/YAPS/tree/main/examples/swerve-sim) with your build:

```sh
./gradlew :swerve-sim:run
```

**Check it:** Connect AdvantageScope to the simulator. The robot drives laps around the blue Hub.

**If it does not work:** If the console shows `YAPS runs WITHOUT MuJoCo`, the native library is not in `yaps-native/build`. Pass its path with `-Dyaps.native.library=...`.
{% endstep %}
{% endstepper %}

## Capture the showcase scenes

```sh
./gradlew runTeaserScenarios
```

This simulates a climb, a volley of balls, a collision of two robots and an intake that shoots. It opens no window and needs the native library from above. Each scene gets a folder in `build/teaser-captures` with three files:

| File | Content |
| --- | --- |
| `scene.xml` | The MJCF that MuJoCo simulated. |
| `states.bin` | Time and `qpos` of every frame, as little-endian `float64` values after a header of 32 bytes. |
| `telemetry.jsonl` | One JSON object per frame with measured values and events such as `impact_peak`. |

To render a frame, load `scene.xml` in MuJoCo, copy the values to `qpos` and call `mj_forward`. The Javadoc of `TeaserCaptureWriter` describes every byte of the header.

## Open a pull request

Push your branch to a fork and open a pull request against `main`. CI runs the same checks on Linux, and builds the native library on Windows and macOS too.

If you use the WPILib libraries without GradleRIO, add what they depend on yourself. An error like `NoClassDefFoundError: us/hebi/quickbuf` means that they are missing. The bundle `wpimath-runtime` in `gradle/libs.versions.toml` lists them.
