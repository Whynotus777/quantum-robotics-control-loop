#!/usr/bin/env bash
# Day-one bring-up of a real ODrive in one command: bus up, drives found by serial, power/thermal/error snapshot, readiness check, nothing moves. Default is a dry run (prints every command and frame, sends nothing); --live does the steps that only read.
# Usage: scripts/day_one.sh --if can0 --layout FILE [--assign SERIAL:NODE ...] [--live]
# --assign shows the node-id frame for a new drive (serial from the label or 'odrive_address enumerate'); this script never sends one, run odrive_address assign by hand.
set -euo pipefail
cd "$(dirname "$0")/.."

IF=can0; LAYOUT=layouts/odrive-3-bringup.layout; LIVE=0; ASSIGN=()
while [ $# -gt 0 ]; do
  case "$1" in
    --if) IF="$2"; shift 2 ;;
    --layout) LAYOUT="$2"; shift 2 ;;
    --assign) ASSIGN+=("$2"); shift 2 ;;
    --live) LIVE=1; shift ;;
    *) echo "unknown option $1" >&2; exit 64 ;;
  esac
done
[ -f "$LAYOUT" ] || { echo "layout $LAYOUT not found" >&2; exit 64; }
NODES="$(awk '$1=="joint" && $3=="odrive" { for (i=4;i<=NF;i++) if ($i ~ /^id=/) { sub(/^id=/,"",$i); printf "%s%s", (n++?",":""), $i } }' "$LAYOUT")"
step() { echo; echo "== $*"; }

step "build"
cargo build -q --release --features socketcan --example readiness --example odrive_address --example odrive_diag
READINESS=target/release/examples/readiness; ADDRESS=target/release/examples/odrive_address; DIAG=target/release/examples/odrive_diag

step "1. bus up (ODrive CAN is classic; the link must come up ERROR-ACTIVE)"
if [ "$LIVE" = 1 ]; then scripts/can_bringup.sh --if "$IF" --classic; else scripts/can_bringup.sh --if "$IF" --classic --dry-run; fi

step "2. drives on the bus, by serial (a new drive has node id 0x3f; autobaud drives answer only once there is traffic)"
if [ "$LIVE" = 1 ]; then "$ADDRESS" enumerate "$IF"; else echo "+ $ADDRESS enumerate $IF"; fi
for a in "${ASSIGN[@]}"; do "$ADDRESS" assign "$IF" "${a%%:*}" "${a##*:}" --dry-run; done

step "3. power, thermal and error snapshot (read-only control.odrive_diag/1)"
if [ -n "$NODES" ]; then
  if [ "$LIVE" = 1 ]; then "$DIAG" --can "$IF" --nodes "$NODES" --report json; else "$DIAG" --can "$IF" --nodes "$NODES" --dry-run; echo "+ $DIAG --can $IF --nodes $NODES --report json"; fi
else
  echo "no odrive joints in $LAYOUT; skipping odrive_diag"
fi

step "4. what readiness will look at (opens no socket)"
"$READINESS" --can "$IF" --layout "$LAYOUT" --dry-run

step "5. readiness, nothing moves (no --yes)"
if [ "$LIVE" = 1 ]; then "$READINESS" --can "$IF" --layout "$LAYOUT"; else echo "+ $READINESS --can $IF --layout $LAYOUT"; fi

echo; if [ "$LIVE" = 1 ]; then echo "done: fix every FAIL above before docs/bring-up.md section 6"; else echo "dry run only: nothing was sent. Re-run with --live to do steps 1, 2, 3 and 5."; fi
