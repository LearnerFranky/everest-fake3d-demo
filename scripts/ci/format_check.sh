#!/usr/bin/env bash
set -euo pipefail

# Format check for C/H files using clang-format.
# Usage:
#   ./scripts/ci/format_check.sh                # Strict on tests/ and modified files; advisory on untouched main/components/
#   ./scripts/ci/format_check.sh --strict-all   # Strict on tests/, main/, and components/
#   ./scripts/ci/format_check.sh --diff <ref>   # Strict on tests/ and files changed relative to <ref>

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO_ROOT"

STRICT_ALL=0
DIFF_REF=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        --strict-all)
            STRICT_ALL=1
            shift
            ;;
        --diff)
            if [[ $# -lt 2 ]]; then
                echo "ERROR: --diff requires a git ref argument" >&2
                exit 2
            fi
            DIFF_REF="$2"
            shift 2
            ;;
        -h|--help)
            sed -n '3,8p' "$0"
            exit 0
            ;;
        *)
            echo "ERROR: Unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

if ! command -v clang-format >/dev/null 2>&1; then
    echo "ERROR: clang-format not found in PATH" >&2
    exit 1
fi

echo "clang-format version: $(clang-format --version)"

# Ensure git works cleanly when mounted inside a container with a different UID.
git_safe() {
    git -c safe.directory="$REPO_ROOT" "$@"
}

collect_files() {
    local dir="$1"
    if [[ -d "$dir" ]]; then
        find "$dir" -type f \( -name '*.c' -o -name '*.h' \) \
            ! -path '*/build/*' \
            ! -path '*/managed_components/*' \
            | sort
    fi
}

FAIL=0

# 1. Strictly check tests/ (always enforced with --Werror)
mapfile -t TEST_FILES < <(collect_files "tests")
if [[ ${#TEST_FILES[@]} -gt 0 ]]; then
    echo "Checking ${#TEST_FILES[@]} file(s) under tests/ (strict)..."
    if ! clang-format --dry-run --Werror "${TEST_FILES[@]}"; then
        echo "FAIL: Formatting violations detected in tests/" >&2
        FAIL=1
    else
        echo "PASS: tests/ formatting clean"
    fi
else
    echo "INFO: No C/H files found under tests/"
fi

# 2. Check main/ and components/ (excluding build/ and managed_components/)
mapfile -t APP_FILES < <({ collect_files "main"; collect_files "components"; } | sort -u)
echo "Scanning ${#APP_FILES[@]} file(s) under main/ and components/..."

# Determine modified files in main/ or components/ that must pass strictly.
declare -A MODIFIED_MAP=()
if [[ -n "$DIFF_REF" ]]; then
    while IFS= read -r f; do
        [[ -n "$f" ]] && MODIFIED_MAP["$f"]=1
    done < <(git_safe diff --name-only --diff-filter=ACMR "$DIFF_REF" -- main components 2>/dev/null || true)
else
    # Compare against HEAD (staged + unstaged) and untracked files
    while IFS= read -r f; do
        [[ -n "$f" ]] && MODIFIED_MAP["$f"]=1
    done < <(git_safe diff --name-only --diff-filter=ACMR HEAD -- main components 2>/dev/null || true)
    while IFS= read -r f; do
        [[ -n "$f" ]] && MODIFIED_MAP["$f"]=1
    done < <(git_safe ls-files --others --exclude-standard -- main components 2>/dev/null || true)
fi

LEGACY_DIRTY=()
STRICT_DIRTY=()

for f in "${APP_FILES[@]}"; do
    if ! clang-format --dry-run --Werror "$f" >/dev/null 2>&1; then
        if [[ $STRICT_ALL -eq 1 ]] || [[ -n "${MODIFIED_MAP[$f]:-}" ]]; then
            STRICT_DIRTY+=("$f")
        else
            LEGACY_DIRTY+=("$f")
        fi
    fi
done

if [[ ${#STRICT_DIRTY[@]} -gt 0 ]]; then
    echo "FAIL: Formatting violations in strict-checked main/components file(s):" >&2
    clang-format --dry-run --Werror "${STRICT_DIRTY[@]}" || true
    FAIL=1
fi

if [[ ${#LEGACY_DIRTY[@]} -gt 0 ]]; then
    echo "ADVISORY: ${#LEGACY_DIRTY[@]} untouched file(s) in main/ and components/ differ from .clang-format:"
    for f in "${LEGACY_DIRTY[@]}"; do
        echo "  - $f"
    done
    echo "ADVISORY: Run with --strict-all to fail on these legacy formatting differences."
elif [[ ${#STRICT_DIRTY[@]} -eq 0 ]]; then
    echo "PASS: All ${#APP_FILES[@]} file(s) in main/ and components/ match .clang-format strictly!"
fi

if [[ $FAIL -ne 0 ]]; then
    exit 1
fi
