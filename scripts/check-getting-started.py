#!/usr/bin/env python3
# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Follows the first tutorial in a new WPILib project, as a student does.

The Java and Gradle code comes straight from docs/documentation/tutorials/getting-started.md, so a
mistake in the page fails this check. The empty project comes from the WPILib VS Code extension.

usage: check-getting-started.py <maven folder> [work folder]

The maven folder holds the YAPS build under test (build/pages-repo/maven/releases, plus the zip
with the native library). Needs Java 25, Python 3 and internet access.
"""

import io
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.request
from pathlib import Path

# Tag v2027.1.1-beta-1. Change both when the tutorial moves to a newer WPILib.
WPILIB_EXTENSION_TAG = "v2027.1.1-beta-1"
WPILIB_EXTENSION_COMMIT = "a12a671108b2c6d75a4ba50bde9ee5a04052b116"

ROOT = Path(__file__).resolve().parent.parent
TUTORIAL = ROOT / "docs/documentation/tutorials/getting-started.md"
RUN_SECONDS = 9

# Runs next to the unchanged robot program and reads the pose that AdvantageScope would show.
WATCHER = """
package check;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.networktables.NetworkTableInstance;

public final class Watch {
  public static void main(String... args) {
    Thread watcher = new Thread(Watch::watch);
    watcher.setDaemon(true);
    watcher.start();
    first.Main.main(args);
  }

  private static void watch() {
    var topic = NetworkTableInstance.getDefault()
        .getStructTopic("/YAPS/RobotPoseCenterRed", Pose3d.struct);
    try (var poses = topic.subscribe(null)) {
      long start = 0;
      while (true) {
        Pose3d pose = poses.get();
        if (pose != null) {
          long now = System.nanoTime();
          start = start == 0 ? now : start;
          double seconds = (now - start) / 1.0e9;
          System.out.println("POSE " + seconds + " " + pose.getX() + " " + pose.getY());
          if (seconds > @SECONDS@) {
            Runtime.getRuntime().halt(0);
          }
        }
        Thread.sleep(50);
      }
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
    }
  }
}
"""


def fail(message):
    sys.exit(f"FAILED: {message}")


def code_block(markdown, language, containing):
    """Returns the one code block of a language that contains a text."""
    blocks = [
        b
        for b in re.findall(rf"^```{language}\n(.*?)^```", markdown, re.S | re.M)
        if containing in b
    ]
    if len(blocks) != 1:
        fail(f"expected one {language} block with '{containing}' in {TUTORIAL.name}, found {len(blocks)}")
    return blocks[0]


def replace_once(text, old, new):
    if text.count(old) != 1:
        fail(f"expected '{old}' once, found it {text.count(old)} times")
    return text.replace(old, new)


def create_empty_project(project):
    """Does what 'WPILib: Create a new project' does, from the same template files."""
    url = f"https://codeload.github.com/wpilibsuite/vscode-wpilib/tar.gz/{WPILIB_EXTENSION_COMMIT}"
    with urllib.request.urlopen(url, timeout=120) as response:
        archive = tarfile.open(fileobj=io.BytesIO(response.read()))
    files = {}
    for member in archive.getmembers():
        path = member.name.partition("/resources/gradle/")[2]
        if member.isfile() and path:
            files[path] = archive.extractfile(member).read()
    for path, data in files.items():
        folder, _, name = path.partition("/")
        if folder in ("shared", "java"):
            target = project / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
    (project / "gradlew").chmod(0o755)
    preferences = project / ".wpilib/wpilib_preferences.json"
    preferences.write_text(replace_once(preferences.read_text(), '"teamNumber": -1', '"teamNumber": 9999'))

    build = (project / "build.gradle").read_text()
    build = replace_once(build, "###GRADLERIOREPLACE###", files["version.txt"].decode().strip())
    build = replace_once(build, "###ROBOTCLASSREPLACE###", "first.Main")
    # The build machine has no screen for the simulation window.
    build = replace_once(build, "wpi.sim.addGui().defaultEnabled = true", "")
    return build


def run_robot(project, name):
    """Runs the project and returns the poses as (seconds, x, y)."""
    print(f"== {name}", flush=True)
    result = subprocess.run(
        ["./gradlew", "run", "--console=plain", "--no-daemon", *os.environ.get("GRADLE_ARGS", "").split()],
        cwd=project,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=900,
    )
    lines = result.stdout.splitlines()
    print("\n".join(line for line in lines if not line.startswith("POSE ")), flush=True)
    if result.returncode != 0:
        fail(f"{name}: './gradlew run' returned {result.returncode}")
    if "WITHOUT MuJoCo" in result.stdout:
        fail(f"{name}: YAPS did not load MuJoCo")
    poses = [tuple(map(float, line.split()[1:])) for line in lines if line.startswith("POSE ")]
    if len(poses) < 50:
        fail(f"{name}: only {len(poses)} robot poses arrived")
    return poses


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit(__doc__)
    maven = Path(sys.argv[1]).resolve()
    work = Path(sys.argv[2] if len(sys.argv) == 3 else tempfile.mkdtemp()).resolve()
    project = work / "tutorial-robot"
    if project.exists():
        shutil.rmtree(project)
    project.mkdir(parents=True)
    tutorial = TUTORIAL.read_text()

    build = create_empty_project(project)

    vendordep = json.loads((ROOT / "vendordep/YAPS.json").read_text())
    if vendordep["jsonUrl"] not in tutorial:
        fail(f"the tutorial does not name the vendordep address {vendordep['jsonUrl']}")
    vendordep["mavenUrls"] = [maven.as_uri()]
    (project / "vendordeps").mkdir()
    (project / "vendordeps/YAPS.json").write_text(json.dumps(vendordep, indent=2))

    build += "\n" + code_block(tutorial, "groovy", "enable-native-access")
    build = replace_once(build, '"first.Main"', '"check.Watch"')
    (project / "build.gradle").write_text(build)

    source = project / "src/main/java"
    robot = code_block(tutorial, "java", "class Robot ")
    for path, text in {
        "first/Main.java": code_block(tutorial, "java", "class Main "),
        "first/robot/Robot.java": robot,
        "check/Watch.java": WATCHER.replace("@SECONDS@", str(RUN_SECONDS)),
    }.items():
        (source / path).parent.mkdir(parents=True, exist_ok=True)
        (source / path).write_text(text)

    poses = run_robot(project, "Watch it drive")
    width = max(p[2] for p in poses) - min(p[2] for p in poses)
    print(f"The robot slid {width:.2f} m from side to side.")
    if not 2.0 < width < 4.0:
        fail("expected about 3 m: 1.5 m/s for 2 s")

    new_line = code_block(tutorial, "java", "ChassisVelocities(-3.0").strip()
    old_line = "world.setFieldRelativeChassisSpeeds(new ChassisVelocities(0.0, speed, 0.0));"
    (source / "first/robot/Robot.java").write_text(replace_once(robot, old_line, new_line))
    poses = run_robot(project, "Break it on purpose")
    last_seconds = [p[1] for p in poses if p[0] > RUN_SECONDS - 3]
    distance = poses[0][1] - poses[-1][1]
    slide = max(last_seconds) - min(last_seconds)
    print(f"The robot drove {distance:.2f} m and moved {slide:.3f} m in the last 3 s.")
    # The Hub is about 1.6 m away. A robot that misses it stops much later, at the far wall.
    if not 0.5 < distance < 3.0 or slide > 0.05:
        fail("expected the robot to hit the Hub and stop")
    print("The tutorial works.")


if __name__ == "__main__":
    main()
