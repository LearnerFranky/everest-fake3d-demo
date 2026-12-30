#!/usr/bin/env bash
set -euo pipefail

# Build production ESP32-S3 firmware cleanly from sdkconfig.defaults and report size.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
git config --global --add safe.directory "$REPO_ROOT" 2>/dev/null || true
cd "$REPO_ROOT"

if ! command -v idf.py >/dev/null 2>&1; then
    if [[ -n "${IDF_PATH:-}" && -f "$IDF_PATH/export.sh" ]]; then
        # shellcheck disable=SC1091
        source "$IDF_PATH/export.sh" >/dev/null
    else
        echo "ERROR: idf.py not found and IDF_PATH/export.sh unavailable" >&2
        exit 1
    fi
fi

export IDF_CCACHE_ENABLE="${IDF_CCACHE_ENABLE:-1}"

# Ensure git safe.directory is happy inside Docker containers mounted with host UID.
git_safe() {
    git -c safe.directory="$REPO_ROOT" "$@"
}

if [[ "${KEEP_SDKCONFIG:-0}" != "1" ]]; then
    echo "Removing stale sdkconfig so build derives strictly from sdkconfig.defaults..."
    rm -f "$REPO_ROOT/sdkconfig" "$REPO_ROOT/sdkconfig.old"
fi

echo "=== Production Firmware Build ==="
idf.py --version
if [[ -n "${PROJECT_VER:-}" ]]; then
    echo "Injecting PROJECT_VER=$PROJECT_VER"
    idf.py -DIDF_TARGET=esp32s3 -DPROJECT_VER="$PROJECT_VER" build
else
    idf.py -DIDF_TARGET=esp32s3 build
fi

echo "=== Firmware Size Report ==="
{
    echo "--- idf.py size ---"
    idf.py size
    echo ""
    echo "--- idf.py size-components ---"
    idf.py size-components
} | tee "$REPO_ROOT/build/size_report.txt"

if [[ -n "${GITHUB_STEP_SUMMARY:-}" ]]; then
    {
        echo "## ESP32-S3 Production Firmware Size"
        if [[ -n "${PROJECT_VER:-}" ]]; then
            echo "Version: \`${PROJECT_VER}\`"
        fi
        echo '```text'
        cat "$REPO_ROOT/build/size_report.txt"
        echo '```'
    } >> "$GITHUB_STEP_SUMMARY"
fi

echo "=== Verifying Required Build Outputs ==="
REQUIRED_FILES=(
    "build/bootloader/bootloader.bin"
    "build/partition_table/partition-table.bin"
    "build/everest_fake3d_demo.bin"
    "build/flash_args"
)

for f in "${REQUIRED_FILES[@]}"; do
    if [[ ! -s "$REPO_ROOT/$f" ]]; then
        echo "ERROR: Missing or empty build artifact: $f" >&2
        exit 1
    fi
    ls -lh "$REPO_ROOT/$f"
done

LOCK_STATUS="$(git_safe status --porcelain dependencies.lock 2>/dev/null || true)"
if [[ -n "$LOCK_STATUS" ]]; then
    echo "WARNING: dependencies.lock was modified during build:" >&2
    echo "$LOCK_STATUS" >&2
fi

echo "PASS: Production firmware build verified."
