#!/usr/bin/env bash
set -euo pipefail

# Build the independent ESP32-S3 QEMU smoke test project and run it in qemu-system-xtensa.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
git config --global --add safe.directory "$REPO_ROOT" 2>/dev/null || true
QEMU_PROJ="$REPO_ROOT/tests/qemu_smoke"
QEMU_BUILD="$QEMU_PROJ/build"
ASSETS_BIN="$REPO_ROOT/assets/everest_assets.bin"

if [[ ! -s "$ASSETS_BIN" ]]; then
    echo "ERROR: Missing assets binary at $ASSETS_BIN" >&2
    exit 1
fi

if ! command -v idf.py >/dev/null 2>&1; then
    if [[ -n "${IDF_PATH:-}" && -f "$IDF_PATH/export.sh" ]]; then
        # shellcheck disable=SC1091
        source "$IDF_PATH/export.sh" >/dev/null
    else
        echo "ERROR: idf.py not found and IDF_PATH/export.sh unavailable" >&2
        exit 1
    fi
fi

if ! command -v qemu-system-xtensa >/dev/null 2>&1; then
    echo "ERROR: qemu-system-xtensa not found in PATH" >&2
    exit 1
fi

export IDF_CCACHE_ENABLE="${IDF_CCACHE_ENABLE:-1}"

cd "$QEMU_PROJ"
if [[ "${KEEP_SDKCONFIG:-0}" != "1" ]]; then
    rm -f "$QEMU_PROJ/sdkconfig" "$QEMU_PROJ/sdkconfig.old"
fi

echo "=== Building independent ESP32-S3 QEMU smoke firmware ==="
idf.py -DIDF_TARGET=esp32s3 build

echo "=== Merging 16MB QEMU flash image (with assets @ 0x410000) ==="
MERGED_IMG="$QEMU_BUILD/qemu_flash.bin"
(
    cd "$QEMU_BUILD"
    mapfile -t FLASH_TOKENS < <(xargs -n1 < flash_args)
    if command -v esptool >/dev/null 2>&1; then
        esptool --chip esp32s3 merge-bin --pad-to-size 16MB -o "$MERGED_IMG" "${FLASH_TOKENS[@]}" 0x410000 "$ASSETS_BIN"
    else
        esptool.py --chip esp32s3 merge_bin --fill-flash-size 16MB -o "$MERGED_IMG" "${FLASH_TOKENS[@]}" 0x410000 "$ASSETS_BIN"
    fi
)
ls -lh "$MERGED_IMG"

echo "=== Booting ESP32-S3 in QEMU (timeout 30s) ==="
python3 - "$MERGED_IMG" <<'PYEOF'
import os
import selectors
import signal
import subprocess
import sys
import time

img_path = sys.argv[1]
timeout_s = 30.0
pass_marker = "[QEMU_SMOKE] ALL_TESTS_PASSED"
fail_markers = (
    "Guru Meditation Error",
    "Backtrace:",
    "assert failed",
    "[QEMU_SMOKE] FAIL",
)

cmd = [
    "qemu-system-xtensa",
    "-nographic",
    "-machine", "esp32s3",
    "-drive", f"file={img_path},if=mtd,format=raw",
    "-no-reboot",
]

print("QEMU cmd:", " ".join(cmd), flush=True)
proc = subprocess.Popen(
    cmd,
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    bufsize=0,
    start_new_session=True,
)

sel = selectors.DefaultSelector()
assert proc.stdout is not None
os.set_blocking(proc.stdout.fileno(), False)
sel.register(proc.stdout, selectors.EVENT_READ)

deadline = time.monotonic() + timeout_s
captured = []
partial = ""
exit_code = 1
reason = "timeout"

def stop_qemu():
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=3)
        except Exception:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:
                pass

try:
    while time.monotonic() < deadline:
        remaining = max(0.05, min(0.5, deadline - time.monotonic()))
        events = sel.select(timeout=remaining)
        if not events:
            if proc.poll() is not None:
                reason = f"qemu exited early (rc={proc.returncode})"
                break
            continue

        chunk = os.read(proc.stdout.fileno(), 4096)
        if not chunk:
            if proc.poll() is not None:
                reason = f"eof (rc={proc.returncode})"
                break
            continue

        text = chunk.decode("utf-8", errors="replace")
        sys.stdout.write(text)
        sys.stdout.flush()
        captured.append(text)
        partial += text

        full_text = "".join(captured)
        for marker in fail_markers:
            if marker in full_text:
                reason = f"failure marker detected: {marker}"
                exit_code = 1
                raise StopIteration

        if pass_marker in full_text:
            # Give stdout a brief moment to flush trailing line if split
            exit_code = 0
            reason = "all smoke tests passed"
            break
except StopIteration:
    pass
finally:
    stop_qemu()
    sel.close()

if exit_code != 0:
    print(f"\nERROR: QEMU smoke test failed ({reason})", file=sys.stderr, flush=True)
    sys.exit(exit_code)

print(f"\nPASS: QEMU smoke test succeeded ({reason})", flush=True)
PYEOF
