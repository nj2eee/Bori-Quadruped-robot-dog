#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
umask 077
export BORI_LOG_DIR="${BORI_LOG_DIR:-$HOME/.local/state/bori/${BORI_PORT:-8787}}"
mkdir -p "$BORI_LOG_DIR"
exec 9>"$BORI_LOG_DIR/.lock"
flock -n 9 || { echo "Recorder already using $BORI_LOG_DIR" >&2; exit 1; }
test -x target/release/bori-diagnostics || cargo build --release --locked
"${BORI_PYTHON:-python3}" -u observe.py "$@" | target/release/bori-diagnostics
