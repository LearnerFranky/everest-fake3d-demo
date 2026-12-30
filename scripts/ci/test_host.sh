#!/usr/bin/env bash
set -euo pipefail

# Build and run Linux host Unity unit tests.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
TEST_DIR="$REPO_ROOT/tests/host_unit"
BUILD_DIR="$TEST_DIR/build"

if [[ -z "${IDF_PATH:-}" ]]; then
    echo "ERROR: IDF_PATH is not set (expected espressif/idf container environment)" >&2
    exit 1
fi

if ! command -v cmake >/dev/null 2>&1; then
    if [[ -n "${IDF_PATH:-}" && -f "$IDF_PATH/export.sh" ]]; then
        # shellcheck disable=SC1091
        source "$IDF_PATH/export.sh" >/dev/null
    fi
fi

echo "=== Building Linux host Unity unit tests ==="
echo "IDF_PATH=$IDF_PATH"
echo "Host compiler: $(command -v gcc || command -v cc)"

rm -rf "$BUILD_DIR"
cmake -S "$TEST_DIR" -B "$BUILD_DIR" -G Ninja
cmake --build "$BUILD_DIR"

echo "=== Running Linux host Unity unit tests ==="
EVEREST_ASSETS_BIN="$REPO_ROOT/assets/everest_assets.bin" \
EVEREST_PARTITIONS_CSV="$REPO_ROOT/partitions.csv" \
"$BUILD_DIR/everest_host_unit"
