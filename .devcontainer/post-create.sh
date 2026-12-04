#!/usr/bin/env bash
set -euo pipefail

MUJOCO_VERSION="4.1.0"
MUJOCO_ROOT="$HOME/.local/mujoco-${MUJOCO_VERSION}"

sudo apt-get update
sudo apt-get install -y --no-install-recommends build-essential cmake ninja-build curl tar clang-tidy cppcheck

if [ ! -d "$MUJOCO_ROOT" ]; then
  mkdir -p "$HOME/.local"
  curl -fsSL \
    "https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz" \
    -o "$HOME/.local/mujoco.tar.gz"
  tar -xzf "$HOME/.local/mujoco.tar.gz" -C "$HOME/.local"
  rm -f "$HOME/.local/mujoco.tar.gz"
fi

cmake -S yaps-native -B yaps-native/build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DYAPS_ENABLE_MUJOCO=ON \
  -DYAPS_MUJOCO_DIR="$MUJOCO_ROOT"
cmake --build yaps-native/build
ctest --test-dir yaps-native/build --output-on-failure

echo "YAPS Codespace ready! Run fast checks anytime with:"
echo "  gradle spotlessApply checkstyleMain checkstyleTest test javadoc -Dyaps.native.library=\"\$YAPS_NATIVE_LIBRARY\""
