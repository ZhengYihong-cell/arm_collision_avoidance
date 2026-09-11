#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [[ -z "${CONDA_PREFIX:-}" ]]; then
    cat >&2 <<'MESSAGE'
ERROR:
No active Conda environment detected.
Please run:
conda activate arm_avoid
MESSAGE
    exit 1
fi
if [[ "${CONDA_DEFAULT_ENV:-}" != "arm_avoid" ]]; then
    printf 'WARNING: expected Conda environment arm_avoid, got %s\n' "${CONDA_DEFAULT_ENV:-unknown}" >&2
fi
for tool in gcc g++ cmake ninja nproc; do
    if ! command -v "$tool" >/dev/null 2>&1; then
        printf 'ERROR: Required build tool not found: %s\n' "$tool" >&2
        exit 1
    fi
done
C_COMPILER="$(command -v gcc)"
CXX_COMPILER="$(command -v g++)"
CMAKE_BIN="$(command -v cmake)"
NINJA_BIN="$(command -v ninja)"
printf 'Project root: %s\nConda prefix: %s\nC compiler: %s\nC++ compiler: %s\nCMake: %s\nNinja: %s\n' \
    "$PROJECT_ROOT" "$CONDA_PREFIX" "$C_COMPILER" "$CXX_COMPILER" "$CMAKE_BIN" "$NINJA_BIN"

cmake \
    -S "$PROJECT_ROOT" \
    -B "$PROJECT_ROOT/build" \
    -G Ninja \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo \
    -DCMAKE_PREFIX_PATH="$CONDA_PREFIX" \
    -DCMAKE_C_COMPILER="$C_COMPILER" \
    -DCMAKE_CXX_COMPILER="$CXX_COMPILER"

cmake --build "$PROJECT_ROOT/build" -j"$(nproc)"
printf '\nCMake compiler cache (CXX is compiled; C is recorded only):\n'
grep -E '^CMAKE_(C|CXX)_COMPILER(:[^=]*)?=' "$PROJECT_ROOT/build/CMakeCache.txt"
