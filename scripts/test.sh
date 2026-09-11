#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [[ ! -f "$PROJECT_ROOT/build/CTestTestfile.cmake" ]]; then
    printf 'ERROR: No configured tests. Run ./scripts/build.sh with BUILD_TESTING enabled first.\n' >&2
    exit 1
fi
ctest --test-dir "$PROJECT_ROOT/build" --output-on-failure --no-tests=error
