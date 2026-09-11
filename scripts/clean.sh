#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
BUILD_DIR="$PROJECT_ROOT/build"

# 多重检查把删除范围限制在脚本所属工程的 build，拒绝符号链接和错误工程根目录。
if [[ "$PROJECT_ROOT" == "/" || "$BUILD_DIR" != "$PROJECT_ROOT/build" ||
      ! -f "$PROJECT_ROOT/CMakeLists.txt" || ! -d "$PROJECT_ROOT/include/arm_avoidance" ||
      -L "$BUILD_DIR" ]]; then
    printf 'ERROR: Refusing to remove an unverified build directory: %s\n' "$BUILD_DIR" >&2
    exit 1
fi
if [[ -e "$BUILD_DIR" && ! -d "$BUILD_DIR" ]]; then
    printf 'ERROR: Build path is not a directory: %s\n' "$BUILD_DIR" >&2
    exit 1
fi
printf 'Removing verified build directory: %s\n' "$BUILD_DIR"
rm -rf -- "$BUILD_DIR"
