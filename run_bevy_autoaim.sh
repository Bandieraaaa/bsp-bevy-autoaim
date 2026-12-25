#!/usr/bin/env bash
set -euo pipefail

BEVY_DIR="/home/bandiera/Desktop/autoaim_ws/bevy_robomaster_simulator"
BRIDGE_DIR="/home/bandiera/Desktop/autoaim_ws/bsp-bevy-autoaim"
BEVY_BIN="${BEVY_DIR}/target/release/daedalus"

if [[ -n "${1:-}" ]]; then
  BRIDGE_BIN="$1"
elif [[ -x "${BRIDGE_DIR}/build/release/student_demo" ]]; then
  BRIDGE_BIN="${BRIDGE_DIR}/build/release/student_demo"
else
  BRIDGE_BIN="${BRIDGE_DIR}/build/student_demo"
fi

if [[ ! -x "${BEVY_BIN}" ]]; then
  echo "Missing ${BEVY_BIN}; run cargo build --release in ${BEVY_DIR} first." >&2
  exit 1
fi
if [[ ! -x "${BRIDGE_BIN}" ]]; then
  echo "Missing ${BRIDGE_BIN}; build ${BRIDGE_DIR} (cmake --preset release && cmake --build --preset release) first." >&2
  exit 1
fi

BRIDGE_PID=""
cleanup() {
  if [[ -n "${BRIDGE_PID}" ]] && kill -0 "${BRIDGE_PID}" 2>/dev/null; then
    kill "${BRIDGE_PID}" 2>/dev/null || true
    wait "${BRIDGE_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

cd "${BRIDGE_DIR}"
"${BRIDGE_BIN}" &
BRIDGE_PID=$!

cd "${BEVY_DIR}"
BEVY_DYLIB_SO="$(find "${BEVY_DIR}/target/release" -name 'libbevy_dylib.so' -print -quit || true)"
RUSTC_LIB="$(rustc --print target-libdir)"
if [[ -n "${BEVY_DYLIB_SO}" ]]; then
  export LD_LIBRARY_PATH="$(dirname "${BEVY_DYLIB_SO}"):${BEVY_DIR}/target/release/deps:${RUSTC_LIB}:${LD_LIBRARY_PATH:-}"
else
  export LD_LIBRARY_PATH="${RUSTC_LIB}:${LD_LIBRARY_PATH:-}"
fi
export BEVY_ASSET_ROOT="${BEVY_DIR}"
export CARGO_MANIFEST_DIR="${BEVY_DIR}"
DAEDALUS_AUTOAIM_ON_START=1 "${BEVY_BIN}"
