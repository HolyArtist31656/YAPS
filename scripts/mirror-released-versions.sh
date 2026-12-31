#!/bin/sh
# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Copies every released version of YAPS from the live Maven repository into a folder. A GitHub Pages
# deployment replaces the whole site, so a version that is not in the folder can no longer be
# downloaded. Fails if a file is missing or does not match its SHA-256 checksum.
#
# Run this before Gradle publishes into the same folder. Gradle then adds the new version to the
# copied maven-metadata.xml, which is where the next run finds the list of versions.
#
# Usage: YAPS_VERSION=1.2.3 sh scripts/mirror-released-versions.sh build/pages-repo
# YAPS_PAGES_URL replaces the address of the site, for tests.

set -eu

[ $# -eq 1 ] || { echo "Usage: $0 <folder>" >&2; exit 2; }
releases="$1/maven/releases/yaps"

# Always copied, even if maven-metadata.xml does not list it.
FIRST_RELEASE="0.11.0"
JAVA_ARTIFACTS="yaps-core yaps-spi yaps-adapters"
# Every version needs all of these files. If a later version adds or drops one, change this script,
# because Pages cannot list what a folder contains.
JAVA_FILES=".pom .module .jar -sources.jar -javadoc.jar"
NATIVE_FILES=".pom -linuxx86-64.zip -linuxarm64.zip -windowsx86-64.zip -osxuniversal.zip"

repository=${GITHUB_REPOSITORY:-Yet-Another-Software-Suite/YAPS}
pages_url=${YAPS_PAGES_URL:-https://${repository%%/*}.github.io/${repository#*/}}
live="$pages_url/maven/releases/yaps"

fail() {
  echo "::error::$1" >&2
  exit 1
}

work=$(mktemp -d "${TMPDIR:-/tmp}/yaps-mirror.XXXXXX")
trap 'rm -rf "$work"' EXIT
trap 'exit 1' HUP INT TERM

# Adds one file to the curl download list.
want() {
  printf 'url = "%s/%s"\noutput = "%s/%s"\n' "$live" "$1" "$releases" "$1" >>"$work/downloads"
  echo "$1" >>"$work/files"
}

for artifact in $JAVA_ARTIFACTS; do
  mkdir -p "$releases/$artifact"
  curl -fsSL --retry 3 --max-time 30 -o "$releases/$artifact/maven-metadata.xml" \
    "$live/$artifact/maven-metadata.xml" ||
    fail "Could not download maven-metadata.xml of $artifact from $live."
done

listed=$(sed -n 's|.*<version>\([^<]*\)</version>.*|\1|p' "$releases/yaps-core/maven-metadata.xml")
versions=$(printf '%s\n' "$FIRST_RELEASE" "$listed" | grep -v -e '^$' -e '-SNAPSHOT$' | sort -u)

for version in $versions; do
  case $version in
    *[!0-9A-Za-z.-]*) fail "Strange version '$version' in maven-metadata.xml." ;;
    "${YAPS_VERSION:-}") fail "YAPS $version is already published and must not be built again." ;;
  esac
  for artifact in $JAVA_ARTIFACTS; do
    for file in $JAVA_FILES; do
      for checksum in "" .md5 .sha1 .sha256 .sha512; do
        want "$artifact/$version/$artifact-$version$file$checksum"
      done
    done
  done
  for file in $NATIVE_FILES; do
    for checksum in "" .sha1 .sha256; do
      want "yaps-native/$version/yaps-native-$version$file$checksum"
    done
  done
done

# The exit code of a parallel download does not cover every file, so the loop below decides.
curl -fsSL --parallel --parallel-max 8 --create-dirs --retry 3 --max-time 300 \
  --config "$work/downloads" || echo "curl reported an error. Checking every file." >&2

while IFS= read -r file; do
  [ -s "$releases/$file" ] || fail "Could not download $live/$file."
  case $file in
    *.md5 | *.sha1 | *.sha256 | *.sha512) continue ;;
  esac
  [ -s "$releases/$file.sha256" ] || fail "Could not download $live/$file.sha256."
  expected=$(cat "$releases/$file.sha256")
  actual=$(sha256sum "$releases/$file" | cut -d ' ' -f 1)
  [ "$expected" = "$actual" ] || fail "$file does not match its SHA-256 checksum."
done <"$work/files"

echo "Copied from $pages_url: $(echo "$versions" | tr '\n' ' ')"
