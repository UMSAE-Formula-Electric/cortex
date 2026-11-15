#!/bin/bash
# Checks formatting and runs clang-tidy over every cortex package, using the .clang-format and
# .clang-tidy at the repository root. Run scripts/build.sh first: clang-tidy needs the
# compile_commands.json files that the build writes into /workspace/build/<package>/.
#
#   src/cortex/scripts/lint.sh          report problems
#   src/cortex/scripts/lint.sh --fix    also rewrite files with clang-format

repository="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_directory="${BUILD_DIRECTORY:-/workspace/build}"
cd "$repository" || exit 1

sources=$(find src \( -name "*.hpp" -o -name "*.cpp" \) | sort)

if [ "$1" == "--fix" ]; then
  # shellcheck disable=SC2086
  clang-format -i $sources
fi

status=0

# shellcheck disable=SC2086
if ! clang-format --dry-run --Werror $sources; then
  echo "clang-format: files above need formatting (run with --fix)"
  status=1
fi

# One "<build directory> <source file>" pair per line, for every source of every built package.
tidy_jobs=""
for package_manifest in $(find src -name package.xml | sort); do
  package_directory=$(dirname "$package_manifest")
  package=$(basename "$package_directory")
  if [ ! -f "$build_directory/$package/compile_commands.json" ]; then
    continue
  fi
  # arena_device.cpp only compiles where the ArenaSDK is installed.
  for source in $(find "$package_directory" -name "*.cpp" ! -name "arena_device.cpp" | sort); do
    tidy_jobs+="$build_directory/$package $source"$'\n'
  done
done

# clang-tidy takes several seconds per file, so the files are checked in parallel.
if ! printf '%s' "$tidy_jobs" | xargs -P "$(nproc)" -n 2 sh -c \
    'clang-tidy -p "$0" --quiet --warnings-as-errors="*" "$1" 2> /dev/null'; then
  status=1
fi

if [ "$status" -eq 0 ]; then
  echo "lint: clean"
fi
exit "$status"
