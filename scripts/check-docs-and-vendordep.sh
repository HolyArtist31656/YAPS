#!/bin/sh
# Copyright (c) 2026 Yet Another Software Suite
# SPDX-License-Identifier: LGPL-3.0-or-later
#
# Checks the docs, Java source text and vendordep/YAPS.json for mistakes that no compiler catches.
# Prints every problem and exits non-zero if there is one. Needs only POSIX tools and git.
#
# Usage: sh scripts/check-docs-and-vendordep.sh

set -eu

root=$(CDPATH='' cd -- "$(dirname -- "$0")/.." && pwd)
cd "$root"

EXPECTED_VERSION="0.1.0-SNAPSHOT"
VENDORDEP="vendordep/YAPS.json"

work=$(mktemp -d "${TMPDIR:-/tmp}/yaps-docs-check.XXXXXX")
trap 'rm -rf "$work"' EXIT
trap 'exit 1' HUP INT TERM
problems="$work/problems"
: >"$problems"

# Copies "file:line:text" matches from stdin to the problem list under one heading.
report() {
  cat >"$work/matches"
  if [ -s "$work/matches" ]; then
    printf '\n%s\n' "$1" >>"$problems"
    sed 's/^/  /' "$work/matches" >>"$problems"
  fi
}

# grep exits 1 when nothing matches, which is the good case here. Real errors still stop the script.
# /dev/null makes grep print the file name even for a single file.
search() {
  pattern=$1
  list=$2
  while IFS= read -r file; do
    status=0
    LC_ALL=C grep -nE -e "$pattern" -- "$file" /dev/null || status=$?
    [ "$status" -le 1 ] || exit "$status"
  done <"$list"
}

{
  echo README.md
  echo MIGRATION.md
  find docs -type f -name '*.md' | sort
} >"$work/markdown"
find yaps-*/src -type f -name '*.java' | sort >"$work/java"
grep '/src/main/' "$work/java" >"$work/java-main"
cat "$work/markdown" "$work/java" >"$work/ascii-files"
cat "$work/markdown" "$work/java-main" >"$work/wording-files"

# An empty list would make every check below pass without looking at anything.
for list in markdown java java-main; do
  if [ "$(wc -l <"$work/$list")" -lt 2 ]; then
    echo "No files found for the $list check. Was the repository layout changed?" >&2
    exit 1
  fi
done

# a) 7-bit ASCII only.
non_ascii=$(printf '[^\001-\177]')
search "$non_ascii" "$work/ascii-files" >"$work/found"
report "Non-ASCII characters (use plain quotes, hyphens and 'deg'):" <"$work/found"

# b) 2027 names: SystemCore and first.robot.
search '[Rr][Oo][Bb][Oo][Rr][Ii][Oo]|(^|[^A-Za-z0-9_])RIO([^A-Za-z0-9_]|$)' \
  "$work/wording-files" >"$work/found"
report "Old controller name (write SystemCore):" <"$work/found"
search 'frc\.robot' "$work/wording-files" >"$work/found"
report "Old robot package (write first.robot):" <"$work/found"

# c) Vendordep year key and version.
if [ -f "$VENDORDEP" ]; then
  grep -n '"frcYear"' "$VENDORDEP" /dev/null >"$work/found" || true
  report "The WPILib 2027 vendordep key is wpilibYear, not frcYear:" <"$work/found"
  if ! grep -Eq '"wpilibYear"[[:space:]]*:[[:space:]]*"[^"]+"' "$VENDORDEP"; then
    echo "$VENDORDEP" | report "Missing wpilibYear value:"
  fi
  if ! grep -q '"version"' "$VENDORDEP"; then
    echo "$VENDORDEP" | report "Missing version:"
  fi
  grep -n '"version"' "$VENDORDEP" /dev/null |
    grep -vF "\"$EXPECTED_VERSION\"" >"$work/found" || true
  report "Version is not $EXPECTED_VERSION:" <"$work/found"
else
  echo "$VENDORDEP" | report "Missing file:"
fi

# d) Balanced code fences, and no numbered headings inside GitBook steppers.
while IFS= read -r file; do
  awk '
    /^[ \t]*```/ { fences++; last = FNR; next }
    fences % 2 == 1 { next }
    /[{]% *stepper *%[}]/ { stepper = 1 }
    /[{]% *endstepper *%[}]/ { stepper = 0 }
    stepper && /^#+[ \t]+([Ss]tep[ \t]+[0-9]|[0-9]+[.):]([ \t]|$))/ {
      print "heading:" FILENAME ":" FNR ":" $0
    }
    END { if (fences % 2 == 1) print "fence:" FILENAME ":" last ": last code fence" }
  ' "$file"
done <"$work/markdown" >"$work/structure"
sed -n 's/^fence://p' "$work/structure" >"$work/found"
report "Odd number of code fences:" <"$work/found"
sed -n 's/^heading://p' "$work/structure" >"$work/found"
report "Numbered heading inside a stepper (GitBook numbers the steps):" <"$work/found"

# e) Every page is listed in the SUMMARY.md of its space.
for space in home documentation api-reference changelog; do
  summary="docs/$space/SUMMARY.md"
  if [ ! -f "$summary" ]; then
    echo "$summary"
    continue
  fi
  find "docs/$space" -type f -name '*.md' ! -name SUMMARY.md | sort | while IFS= read -r page; do
    grep -qF "](${page#"docs/$space/"})" "$summary" || echo "$page is not in $summary"
  done
done >"$work/found"
report "Page or summary missing:" <"$work/found"

# f) No personal machine names or sandbox paths. The brackets keep this file from matching itself.
status=0
git grep -nIE -e 'nmo[e]1' -e 'claude-sandbo[x]' -e '/home/claud[e]' -- . >"$work/found" || status=$?
if [ "$status" -gt 1 ]; then
  echo "git grep failed. Run this script inside a git checkout." >&2
  exit 1
fi
report "Personal or sandbox path in a tracked file:" <"$work/found"

if [ -s "$problems" ]; then
  echo "Docs and vendordep check failed." >&2
  cat "$problems" >&2
  exit 1
fi
echo "Docs and vendordep check passed ($(wc -l <"$work/ascii-files" | tr -d ' ') files)."
