#!/usr/bin/env bash
# clang-format check + clang-tidy over project sources (needs build/release/compile_commands.json).
# Usage: scripts/lint.sh [--fix]
set -euo pipefail
cd "$(dirname "$0")/.."
mapfile -t files < <(git ls-files '*.cpp' '*.hpp' 'embedded/*.c' 'embedded/*.h')
if [[ "${1:-}" == "--fix" ]]; then
  clang-format -i "${files[@]}"
else
  clang-format --dry-run --Werror "${files[@]}"
fi
if [[ ! -f build/release/compile_commands.json ]]; then
  cmake --preset release >/dev/null
fi
mapfile -t tus < <(git ls-files 'src/*.cpp' 'apps/*.cpp' 'bench/*.cpp')
clang-tidy -p build/release --quiet "${tus[@]}"
echo "lint OK"
