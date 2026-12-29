#!/usr/bin/env bash
set -euo pipefail

# Package split firmware release artifacts and flattened flash_args (excluding assets/everest_assets.bin).
# Usage: ./scripts/ci/package_release.sh [version] [out_dir]

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
VERSION="${1:-dev-local}"
OUT_DIR="${2:-$REPO_ROOT/dist/release}"

if [[ "$OUT_DIR" != /* ]]; then
    OUT_DIR="$REPO_ROOT/$OUT_DIR"
fi

BUILD_DIR="$REPO_ROOT/build"
SRC_BOOTLOADER="$BUILD_DIR/bootloader/bootloader.bin"
SRC_PARTTABLE="$BUILD_DIR/partition_table/partition-table.bin"
SRC_APP="$BUILD_DIR/everest_fake3d_demo.bin"
SRC_FLASH_ARGS="$BUILD_DIR/flash_args"

for src in "$SRC_BOOTLOADER" "$SRC_PARTTABLE" "$SRC_APP" "$SRC_FLASH_ARGS"; do
    if [[ ! -s "$src" ]]; then
        echo "ERROR: Missing or empty build output: $src" >&2
        exit 1
    fi
done

echo "=== Packaging Split Release Artifacts (version=$VERSION) ==="
rm -rf "$OUT_DIR"
mkdir -p "$OUT_DIR"

cp "$SRC_BOOTLOADER" "$OUT_DIR/bootloader.bin"
cp "$SRC_PARTTABLE" "$OUT_DIR/partition-table.bin"
cp "$SRC_APP" "$OUT_DIR/everest_fake3d_demo.bin"

# Flatten nested relative paths (e.g., bootloader/bootloader.bin -> bootloader.bin)
# while preserving all esptool flags and flash offsets.
sed -E \
    -e 's#bootloader/bootloader\.bin#bootloader.bin#g' \
    -e 's#partition_table/partition-table\.bin#partition-table.bin#g' \
    "$SRC_FLASH_ARGS" > "$OUT_DIR/flash_args"

# Verify no nested path separators remain for binary filenames.
if grep -qE '(bootloader/|partition_table/)' "$OUT_DIR/flash_args"; then
    echo "ERROR: Failed to flatten paths in $OUT_DIR/flash_args" >&2
    cat "$OUT_DIR/flash_args" >&2
    exit 1
fi

(
    cd "$OUT_DIR"
    sha256sum bootloader.bin partition-table.bin everest_fake3d_demo.bin flash_args > SHA256SUMS.txt
    sha256sum -c SHA256SUMS.txt
)

echo "=== Packaged files in $OUT_DIR ==="
ls -lh "$OUT_DIR"
echo "=== Flattened flash_args ==="
cat "$OUT_DIR/flash_args"
echo "NOTE: assets/everest_assets.bin is intentionally excluded (flash separately at 0x410000)."
