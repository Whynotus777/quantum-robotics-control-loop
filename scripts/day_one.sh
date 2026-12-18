#!/usr/bin/env bash
# Day-one bring-up of a real robot in one command: bus up, ODrive drives found by serial, a read-only health snapshot (odrive_diag for ODrive-only layouts, bus_diag for every vendor), readiness check, nothing moves. Default is a dry run (prints every command and frame, sends nothing); --live does the steps that only read and saves the snapshot JSON plus a control.day_one/1 receipt (summary.json) under the artifact directory, also when a step fails.
# Usage: scripts/day_one.sh --if can0 --layout FILE [--assign SERIAL:NODE ...] [--out DIR] [--live]
# --assign shows the node-id frame for a new drive (serial from the label or 'odrive_address enumerate'); this script never sends one, run odrive_address assign by hand.
set -uo pipefail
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
VENDORS="$(awk '$1=="joint" { print $3 }' "$LAYOUT" | sort -u | tr '\n' ' ')"
BUSES="$(awk '$1=="bus" { print $2 }' "$LAYOUT" | tr '\n' ' ')"
step() { echo; echo "== $*"; }
json_str() { printf '"%s"' "$(printf '%s' "$1" | sed 's/[\\"]/\\&/g')"; }

# Receipt state, written to $OUT/summary.json at the end of a live run.
BUS_UP=0; ENUMERATE=null; READY=null; READY_STATUS=not_run; BUSES_JSON=(); IFACES=("$IF"); OK=1
receipt() {
  local buses; buses="$(IFS=,; echo "${BUSES_JSON[*]}")"
  local ifaces=""; for i in "${IFACES[@]}"; do ifaces+="${ifaces:+,}$(json_str "$i")"; done
  printf '{"schema":"control.day_one/1","timestamp":"%s","layout":%s,"interfaces":[%s],"bus_up_exit":%s,"enumerate_exit":%s,"buses":[%s],"readiness_exit":%s,"readiness_status":"%s","readiness_path":%s,"ok":%s}\n' \
    "$(date -u +%Y-%m-%dT%H:%M:%SZ)" "$(json_str "$LAYOUT")" "$ifaces" "$BUS_UP" "$ENUMERATE" "$buses" "$READY" "$READY_STATUS" "$(json_str "$OUT/readiness.json")" "$([ "$OK" = 1 ] && echo true || echo false)" > "$OUT/summary.json"
  echo "saved $OUT/summary.json"
}
# Ends a live run: writes the receipt, then exits with the given status.
finish() { receipt; exit "$1"; }

step "build"
cargo build -q --release --features socketcan --example readiness --example odrive_address --example odrive_diag --example bus_diag || exit 1
READINESS=target/release/examples/readiness; ADDRESS=target/release/examples/odrive_address; DIAG=target/release/examples/odrive_diag; BUSDIAG=target/release/examples/bus_diag

step "1. bus up (ODrive CAN is classic; the link must come up ERROR-ACTIVE)"
if [ "$LIVE" != 1 ]; then
  scripts/can_bringup.sh --if "$IF" --classic --dry-run
elif [[ "$IF" == vcan* ]]; then
  echo "$IF is virtual CAN: already up, nothing to configure"
else
  scripts/can_bringup.sh --if "$IF" --classic || BUS_UP=$?
fi

if [[ "$VENDORS" == *odrive* ]]; then
  step "2. drives on the bus, by serial (a new drive has node id 0x3f; autobaud drives answer only once there is traffic)"
  if [ "$LIVE" = 1 ]; then
    ENUMERATE=0; "$ADDRESS" enumerate "$IF" || ENUMERATE=$?
  else
    echo "+ $ADDRESS enumerate $IF"
  fi
  for a in "${ASSIGN[@]}"; do "$ADDRESS" assign "$IF" "${a%%:*}" "${a##*:}" --dry-run; done
fi

step "3. health snapshot (read-only; layout vendors: ${VENDORS% })"
[ "$LIVE" = 1 ] && mkdir -p "$OUT"
snapshot() { # snapshot TOOL FILE ARGS...: live runs the tool, saves its JSON and remembers a failure; dry run prints the plan and the command
  local tool="$1" file="$2"; shift 2
  if [ "$LIVE" = 1 ]; then
    local code=0
    "$tool" "$@" --report json > "$OUT/$file" || code=$?
    cat "$OUT/$file"
    echo "saved $OUT/$file (exit $code)"
    [ "$code" = 0 ] || OK=0
    SNAP_CODE=$code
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
  [ "$bif" = "$IF" ] || IFACES+=("$bif")
  snapshot "$BUSDIAG" "bus_diag-bus$b.json" --can "$bif" --layout "$LAYOUT" --bus "$b"
  [ "$LIVE" = 1 ] && BUSES_JSON+=("{\"bus\":$b,\"interface\":$(json_str "$bif"),\"path\":$(json_str "$OUT/bus_diag-bus$b.json"),\"exit\":$SNAP_CODE}")
done

step "4. what readiness will look at (opens no socket)"
"$READINESS" --can "$IF" --layout "$LAYOUT" --dry-run

step "5. readiness, nothing moves (no --yes)"
if [ "$LIVE" = 1 ]; then
  READY=0; "$READINESS" --can "$IF" --layout "$LAYOUT" --report json > "$OUT/readiness.json" || READY=$?
  cat "$OUT/readiness.json"
  # The status comes from the control.readiness/1 report: ready, not_ready (a proved item UNKNOWN, as the safe-stop drill is without --yes) or fail; an unreadable report counts as fail.
  READY_STATUS=$(grep -o '"status":"[a-z_]*"' "$OUT/readiness.json" | head -1 | cut -d'"' -f4)
  READY_STATUS="${READY_STATUS:-fail}"
  [ "$READY_STATUS" = fail ] && OK=0
else
  echo "+ $READINESS --can $IF --layout $LAYOUT --report json > $OUT/readiness.json"
fi

echo
if [ "$LIVE" = 1 ]; then
  [ "$BUS_UP" = 0 ] || OK=0
  [ "$OK" = 1 ] || echo "not ok: see $OUT/summary.json"
  echo "done: fix every FAIL above before docs/bring-up.md section 6"
  finish "$([ "$OK" = 1 ] && echo 0 || echo 1)"
else
  echo "would write $OUT/readiness.json (control.readiness/1) and $OUT/summary.json (control.day_one/1) on --live"
  echo "dry run only: nothing was sent. Re-run with --live to do steps 1, 2, 3 and 5."
fi
