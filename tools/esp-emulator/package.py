"""Build a self-contained firmware payload for the online ESP-EMU viewer."""
import base64
import gzip
import json
import os
import shutil
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = ROOT / "build/emu"
IDF = OUT / "idf"


def accelerator():
    local = OUT / "compiler/ziglang" / ("zig.exe" if os.name == "nt" else "zig")
    zig = local if local.exists() else shutil.which("zig")
    if not zig:
        raise SystemExit("Install Zig with python -m pip install --target build/emu/compiler ziglang==0.14.1")
    binary = OUT / "render.wasm"
    subprocess.run([
        zig, "cc", "-target", "wasm32-wasi", "-mexec-model=reactor", "-O3", "-s",
        "-Itools/esp-emulator/wasm", "-Icomponents/app_everest/include",
        "-Icomponents/everest_common/include", "-Icomponents/svc_assets/include",
        "components/app_everest/src/app_everest_renderer.c", "tools/esp-emulator/wasm/render.c",
        "-o", binary,
    ], cwd=ROOT, check=True, env={
        **os.environ, "ZIG_GLOBAL_CACHE_DIR": str(OUT / "zig-cache"),
        "ZIG_LOCAL_CACHE_DIR": str(OUT / "zig-local"),
    })
    return base64.b64encode(binary.read_bytes()).decode("ascii")


def merge():
    config = json.loads((IDF / "config/sdkconfig.json").read_text(encoding="utf-8"))
    if config["EVEREST_WIFI_SSID"] or config["EVEREST_WIFI_PASSWORD"]:
        raise ValueError("Build with empty Wi-Fi credentials for the emulator.")
    flash = json.loads((IDF / "flasher_args.json").read_text(encoding="utf-8"))
    parts = {int(k, 0): (IDF / v).read_bytes() for k, v in flash["flash_files"].items()}
    if any(tag not in parts[0x10000] for tag in (b"@FRAME:", b"@DRAW:")):
        raise ValueError("Rebuild with -D EVEREST_EMU=ON")
    assets = (ROOT / "assets/everest_assets.bin").read_bytes()
    if len(assets) > 0x400000 or not assets.startswith(b"EVST"):
        raise ValueError("Invalid Everest assets")
    parts[0x410000] = assets
    image = bytearray()
    for offset, data in sorted(parts.items()):
        if offset < len(image):
            raise ValueError("Flash partitions overlap")
        image.extend(b"\xff" * (offset - len(image)))
        image.extend(data)
    return image


if __name__ == "__main__":
    firmware = merge()
    (OUT / "everest-esp32s3.bin").write_bytes(firmware)
    payload = base64.b64encode(gzip.compress(firmware, mtime=0)).decode("ascii")
    template = (HERE / "viewer.html").read_text(encoding="utf-8")
    template = template.replace("__ACCELERATOR__", accelerator())
    template = template.replace("__WORKER__", (HERE / "worker.js").read_text(encoding="utf-8"))
    (OUT / "Everest.html").write_text(template.replace("__FIRMWARE__", payload), encoding="utf-8")
    print(OUT / "Everest.html")
