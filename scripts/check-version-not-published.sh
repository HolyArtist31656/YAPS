#!/bin/sh
# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Decides if this version of YAPS should be published. Gradle keeps a version it has downloaded, so a
# release that is rebuilt in place gives teams different code under one number.
#
# Writes should_publish=true or should_publish=false to $GITHUB_OUTPUT. A version that is already
# public is not an error, because most merges to main do not change the version.
#
# Looks at the live GitHub Pages site, and at the gh-pages branch if there is one. Today the site is
# deployed as a workflow artifact and has no branch. Fails if there is no clear answer, or if Gradle
# and the workflow disagree about the version.
#
# Usage: YAPS_VERSION=1.2.3 sh scripts/check-version-not-published.sh
# YAPS_PAGES_URL replaces the address of the site, for tests.

set -eu

root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
cd "$root"

ARTIFACTS="yaps-core yaps-spi yaps-adapters yaps-native"
repository=${GITHUB_REPOSITORY:-Yet-Another-Software-Suite/YAPS}
pages_url=${YAPS_PAGES_URL:-https://${repository%%/*}.github.io/${repository#*/}}

fail() {
  echo "::error::$1" >&2
  exit 1
}

decide() {
  echo "should_publish=$1"
  [ -z "${GITHUB_OUTPUT:-}" ] || echo "should_publish=$1" >>"$GITHUB_OUTPUT"
  exit 0
}

already_published() {
  echo "::notice::YAPS $version is already published ($1), so nothing is published. For a release, \
choose a new version in build.gradle.kts, publish-maven-pages.yml and vendordep/YAPS.json."
  decide false
}

# The Java jars get their version from Gradle and the native zips from the workflow. If the two
# differ, one of them could replace a release that this script did not look for.
version=$(sed -n 's/^ *version = "\([^"]*\)"$/\1/p' build.gradle.kts)
[ -n "$version" ] || fail "No version found in build.gradle.kts."
[ "$version" = "${YAPS_VERSION:-}" ] ||
  fail "build.gradle.kts has version $version, but YAPS_VERSION is '${YAPS_VERSION:-}'."

case $version in
  *-SNAPSHOT)
    echo "$version is a snapshot. It may be published again."
    decide true
    ;;
esac

# git ls-remote exits with 2 if the branch does not exist.
status=0
git ls-remote --exit-code origin refs/heads/gh-pages >/dev/null || status=$?
case $status in
  0)
    git fetch --quiet --depth=1 origin refs/heads/gh-pages
    for artifact in $ARTIFACTS; do
      directory="maven/releases/yaps/$artifact/$version"
      found=$(git ls-tree FETCH_HEAD -- "$directory")
      [ -z "$found" ] || already_published "origin/gh-pages:$directory"
    done
    ;;
  2) echo "There is no origin/gh-pages branch. Checking only the live site." ;;
  *) fail "Could not ask origin for the gh-pages branch (git exit code $status)." ;;
esac

# Pages does not list folders, so look for the .pom that every version directory has.
present=""
missing=""
for artifact in $ARTIFACTS; do
  url="$pages_url/maven/releases/yaps/$artifact/$version/$artifact-$version.pom"
  code=$(curl -sSL --retry 3 --max-time 30 -H 'Cache-Control: no-cache' \
    -o /dev/null -w '%{http_code}' "$url") || fail "Could not reach $url."
  case $code in
    404) missing="$missing $artifact" ;;
    200) present="$present $artifact" ;;
    *) fail "Unexpected HTTP status $code from $url." ;;
  esac
done

if [ -n "$present" ]; then
  [ -z "$missing" ] || fail "YAPS $version is only partly published. Missing:$missing."
  already_published "$pages_url"
fi
echo "YAPS $version is not published yet."
decide true
