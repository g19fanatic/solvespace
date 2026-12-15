#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
OUT_BASE="${1:-/tmp/chamfer_verify}"
FILTER="${2:-}"

RAW_DIR="$OUT_BASE/raw"
SHEETS_DIR="$OUT_BASE/sheets"
mkdir -p "$RAW_DIR" "$SHEETS_DIR"

cmake --build "$REPO_ROOT/build" --target chamfer-verify -j"$(nproc)"
if [ -n "$FILTER" ]; then
    "$REPO_ROOT/build/bin/chamfer-verify" --repo "$REPO_ROOT" --out "$RAW_DIR" --filter "$FILTER"
else
    "$REPO_ROOT/build/bin/chamfer-verify" --repo "$REPO_ROOT" --out "$RAW_DIR"
fi
python3 "$REPO_ROOT/tools/chamfer_verify/make_sheets.py" "$RAW_DIR" "$SHEETS_DIR"
cp "$RAW_DIR/score.json" "$OUT_BASE/score.json"
