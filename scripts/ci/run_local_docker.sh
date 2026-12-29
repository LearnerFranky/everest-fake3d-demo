#!/usr/bin/env bash
set -euo pipefail

# Build local CI Docker image if needed and execute the full CI pipeline in Docker.
# Usage: ./scripts/ci/run_local_docker.sh [--rebuild-image]

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGE_TAG="${EVEREST_CI_IMAGE:-everest-ci:idf-v6.1}"
DOCKERFILE="$REPO_ROOT/docker/ci.Dockerfile"
REBUILD_IMAGE=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        --rebuild-image)
            REBUILD_IMAGE=1
            shift
            ;;
        -h|--help)
            sed -n '3,5p' "$0"
            exit 0
            ;;
        *)
            echo "ERROR: Unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

if [[ $REBUILD_IMAGE -eq 1 ]] || ! docker image inspect "$IMAGE_TAG" >/dev/null 2>&1; then
    echo "=== Building Docker CI image: $IMAGE_TAG ==="
    docker build -f "$DOCKERFILE" -t "$IMAGE_TAG" "$REPO_ROOT"
else
    echo "=== Using existing Docker CI image: $IMAGE_TAG ==="
fi

CACHE_BASE="${XDG_CACHE_HOME:-$HOME/.cache}/everest-ci"
mkdir -p "$CACHE_BASE/ccache" "$CACHE_BASE/components" "$CACHE_BASE/home"

HOST_UID="$(id -u)"
HOST_GID="$(id -g)"

docker run --rm \
    -u "${HOST_UID}:${HOST_GID}" \
    -v "$REPO_ROOT:/workspace" \
    -v "$CACHE_BASE/ccache:/cache/ccache" \
    -v "$CACHE_BASE/components:/cache/components" \
    -v "$CACHE_BASE/home:/cache/home" \
    -w /workspace \
    -e HOME=/cache/home \
    -e CCACHE_DIR=/cache/ccache \
    -e IDF_COMPONENT_CACHE_PATH=/cache/components \
    -e IDF_CCACHE_ENABLE=1 \
    -e TERM=xterm-256color \
    "$IMAGE_TAG" \
    bash -euo pipefail -c '
        run_stage() {
            local name="$1"
            shift
            local t0
            t0="$(date +%s)"
            echo ""
            echo "=============================================================================="
            echo "STAGE: $name"
            echo "=============================================================================="
            "$@"
            local dt=$(( $(date +%s) - t0 ))
            echo ">>> STAGE DONE: $name (${dt}s)"
        }

        TOTAL_T0="$(date +%s)"
        run_stage "1/5 Format Check (clang-format)" ./scripts/ci/format_check.sh
        run_stage "2/5 Linux Host Unity Unit Tests" ./scripts/ci/test_host.sh
        run_stage "3/5 Production Firmware Build & Size" ./scripts/ci/build_prod.sh
        run_stage "4/5 ESP32-S3 QEMU Smoke Test" ./scripts/ci/test_qemu.sh
        run_stage "5/5 Split Release Packaging" ./scripts/ci/package_release.sh dev-local dist/release
        TOTAL_DT=$(( $(date +%s) - TOTAL_T0 ))
        echo ""
        echo "=============================================================================="
        echo "ALL 5 CI STAGES PASSED (${TOTAL_DT}s total)"
        echo "=============================================================================="
    '
