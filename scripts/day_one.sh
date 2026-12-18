#!/usr/bin/env bash
# Day-one bring-up of a real robot in one command: bus up, ODrive drives found by serial, a read-only health snapshot (odrive_diag for ODrive-only layouts, bus_diag for every vendor), readiness check, nothing moves. Default is a dry run (prints every command and frame, sends nothing); --live does the steps that only read and saves the snapshot JSON under the artifact directory.
# Usage: scripts/day_one.sh --if can0 --layout FILE [--assign SERIAL:NODE ...] [--out DIR] [--live]
# --assign shows the node-id frame for a new drive (serial from the label or 'odrive_address enumerate'); this script never sends one, run odrive_address assign by hand.
set -euo pipefail
cd "$(dirname "$0")/.."

IF=can0; LAYOUT=layouts/odrive-3-bringup.layout; LIVE=0; OUT=day-one-artifacts; ASSIGN=()
while [ $# -gt 0 ]; do
  case "$1" in
    --if) IF="$2"; shift 2 ;;
    --layout) LAYOUT="$2"; shift 2 ;;
    --assign) ASSIGN+=("$2"); shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    --live) LIVE=1; shift ;;
    *) echo "unknown option $1" >&2; exit 64 ;;
  esac
done
[ -f "$LAYOUT" ] || { echo "layout $LAYOUT not found" >&2; exit 64; }
# Vendors of the layout's joints on the bus this interface carries are not separated here: any non-ODrive joint makes the layout mixed.
VENDORS="$(awk '$1=="joint" { print $3 }' "$LAYOUT" | sort -u | tr '\n' ' ')"
BUSES="$(awk '$1=="bus" { print $2 }' "$LAYOUT" | tr '\n' ' ')"
step() { echo; echo "== $*"; }

step "build"
cargo build -q --release --features socketcan --example readiness --example odrive_address --example odrive_diag --example bus_diag
READINESS=target/release/examples/readiness; ADDRESS=target/release/examples/odrive_address; DIAG=target/release/examples/odrive_diag; BUSDIAG=target/release/examples/bus_diag

step "1. bus up (ODrive CAN is classic; the link must come up ERROR-ACTIVE)"
if [ "$LIVE" = 1 ]; then scripts/can_bringup.sh --if "$IF" --classic; else scripts/can_bringup.sh --if "$IF" --classic --dry-run; fi

if [[ "$VENDORS" == *odrive* ]]; then
  step "2. drives on the bus, by serial (a new drive has node id 0x3f; autobaud drives answer only once there is traffic)"
  if [ "$LIVE" = 1 ]; then "$ADDRESS" enumerate "$IF"; else echo "+ $ADDRESS enumerate $IF"; fi
  for a in "${ASSIGN[@]}"; do "$ADDRESS" assign "$IF" "${a%%:*}" "${a##*:}" --dry-run; done
fi

step "3. health snapshot (read-only; layout vendors: ${VENDORS% })"
SNAP_FAIL=0
if [ "$LIVE" = 1 ]; then mkdir -p "$OUT"; fi
snapshot() { # snapshot TOOL FILE ARGS...: live runs the tool, saves its JSON and remembers a failure; dry run prints the plan and the command
  local tool="$1" file="$2"; shift 2
  if [ "$LIVE" = 1 ]; then
    local code=0
    "$tool" "$@" --report json > "$OUT/$file" || code=$?
    cat "$OUT/$file"
    echo "saved $OUT/$file (exit $code)"
    [ "$code" = 0 ] || SNAP_FAIL=1
  else
    "$tool" "$@" --dry-run
    echo "+ $tool $* --report json > $OUT/$file"
  fi
}
if [ "$VENDORS" = "odrive " ]; then
  snapshot "$DIAG" odrive_diag.json --can "$IF" --layout "$LAYOUT"
fi
# One bus is read on --if; with several buses, bus N is read on canN.
for b in $BUSES; do
  bif="$IF"; [ "$(echo $BUSES | wc -w)" = 1 ] || bif="can$b"
  snapshot "$BUSDIAG" "bus_diag-bus$b.json" --can "$bif" --layout "$LAYOUT" --bus "$b"
done

step "4. what readiness will look at (opens no socket)"
"$READINESS" --can "$IF" --layout "$LAYOUT" --dry-run

step "5. readiness, nothing moves (no --yes)"
if [ "$LIVE" = 1 ]; then "$READINESS" --can "$IF" --layout "$LAYOUT"; else echo "+ $READINESS --can $IF --layout $LAYOUT"; fi

echo
if [ "$LIVE" = 1 ]; then
  [ "$SNAP_FAIL" = 0 ] || echo "snapshot reported a fault or a silent joint: see $OUT"
  echo "done: fix every FAIL above before docs/bring-up.md section 6"
  exit "$SNAP_FAIL"
else
  echo "dry run only: nothing was sent. Re-run with --live to do steps 1, 2, 3 and 5."
fi
