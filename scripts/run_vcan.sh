#!/usr/bin/env bash
# Runs the SocketCAN driver over a virtual CAN bus (the ignored vcan test, then the loop demo against the simulated drive), so the real CAN path is verified with no hardware.
# Usage: scripts/run_vcan.sh   (env: CAN_IF=vcan0 SECONDS_RUN=3). Needs root or sudo and the vcan kernel module; prints SKIP and exits 0 when the interface cannot be created.
set -euo pipefail
cd "$(dirname "$0")/.."
export CAN_IF="${CAN_IF:-vcan0}" SECONDS_RUN="${SECONDS_RUN:-3}"

if ! ip link show "$CAN_IF" >/dev/null 2>&1; then
  SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo -n"
  $SUDO modprobe vcan 2>/dev/null || true
  if ! { $SUDO ip link add dev "$CAN_IF" type vcan && $SUDO ip link set up "$CAN_IF"; } 2>/dev/null; then
    echo "SKIP: cannot create $CAN_IF (needs root and the vcan module)"; exit 0
  fi
fi

cargo build -q --release --features socketcan --example can_sim_drive --bin control_loop_demo
cargo test -q --release --features socketcan --test can_vcan -- --ignored

target/release/examples/can_sim_drive --can "$CAN_IF" --seconds $((SECONDS_RUN + 2)) &
drive=$!; trap 'kill "$drive" 2>/dev/null || true' EXIT
sleep 0.5
out="$(target/release/control_loop_demo --can "$CAN_IF" --seconds "$SECONDS_RUN")"; echo "$out"
grep -q 'safety *: Running' <<<"$out" || { echo "FAIL: loop did not finish Running over $CAN_IF" >&2; exit 1; }
echo "OK: demo ran over $CAN_IF"
