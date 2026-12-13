#!/usr/bin/env bash
# Brings up a CAN interface (gs_usb/candleLight, PEAK or the Jetson's mttcan) at the chosen bit rates, verifies the link, scans for drives, and only with --confirm-first-motion runs the guarded one-joint test.
# Usage: scripts/can_bringup.sh --if can0 [--type gs_usb|peak_usb|mttcan] [--bitrate 1000000] [--fd-data 5000000 | --classic] [--sample-point 0.8]
#                               [--layout FILE] [--vendor generic|ak|ak-servo|rmd|odrive --id N [--torque-cap NM] [--delta RAD] [--hz HZ] [--confirm-first-motion]] [--dry-run]
# Needs root or sudo for ip(8), and can-utils for candump. --dry-run prints the commands and runs nothing. The type is read from the interface's kernel driver when omitted.
set -euo pipefail
cd "$(dirname "$0")/.."

IF=""; LAYOUT=""; TYPE=""; BITRATE=1000000; FD_DATA=5000000; SAMPLE=0.8; VENDOR=""; ID=1; DRY=0; CONFIRM=(); MOTION=()
while [ $# -gt 0 ]; do
  case "$1" in
    --if) IF="$2"; shift 2 ;;
    --layout) LAYOUT="$2"; shift 2 ;;
    --type) TYPE="$2"; shift 2 ;;
    --bitrate) BITRATE="$2"; shift 2 ;;
    --fd-data) FD_DATA="$2"; shift 2 ;;
    --classic) FD_DATA=""; shift ;;
    --sample-point) SAMPLE="$2"; shift 2 ;;
    --vendor) VENDOR="$2"; shift 2 ;;
    --id) ID="$2"; shift 2 ;;
    --torque-cap|--delta|--hz) MOTION+=("$1" "$2"); shift 2 ;;
    --confirm-first-motion) CONFIRM=(--confirm-first-motion); shift ;;
    --dry-run) DRY=1; shift ;;
    *) echo "unknown option $1" >&2; exit 64 ;;
  esac
done
[ -n "$IF" ] || { echo "--if IFACE is required" >&2; exit 64; }

SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo -n"
run() { if [ "$DRY" = 1 ]; then echo "+ $*"; else "$@"; fi; }
fail() { echo "FAIL: $*" >&2; exit 1; }

if [ -z "$TYPE" ]; then
  TYPE="$(basename "$(readlink -f "/sys/class/net/$IF/device/driver" 2>/dev/null)" 2>/dev/null || true)"
  if [ "$DRY" = 1 ] && [ -z "$TYPE" ]; then TYPE=gs_usb; fi
fi
case "$TYPE" in
  gs_usb|peak_usb|mttcan) ;;
  *) fail "cannot tell the adapter type of $IF (got '$TYPE'); pass --type gs_usb, peak_usb or mttcan" ;;
esac
echo "== $IF: $TYPE, ${BITRATE} bit/s${FD_DATA:+, FD data ${FD_DATA} bit/s}"

# 1. Configure. The Jetson's mttcan needs its modules loaded; berr-reporting makes the kernel count bus errors; FD needs an FD-capable adapter (candleLight FD, PCAN-USB FD, mttcan).
if [ "$TYPE" = mttcan ]; then for m in can can_raw mttcan; do run $SUDO modprobe "$m"; done; fi
run $SUDO ip link set "$IF" down
fd=(); if [ -n "$FD_DATA" ]; then fd=(dbitrate "$FD_DATA" fd on); fi
run $SUDO ip link set "$IF" type can bitrate "$BITRATE" sample-point "$SAMPLE" "${fd[@]}" berr-reporting on restart-ms 0
run $SUDO ip link set "$IF" txqueuelen 1000
run $SUDO ip link set "$IF" up

# 2. Verify: the link must be error-active at the bit rates asked for; any traffic on the bus is shown.
if [ "$DRY" = 1 ]; then
  echo "+ ip -details -statistics link show $IF   (must be ERROR-ACTIVE at bitrate $BITRATE${FD_DATA:+ dbitrate $FD_DATA})"
  echo "+ candump -n 20 -T 2000 $IF"
else
  details="$(ip -details -statistics link show "$IF")"
  echo "$details" | sed -n '/can </,/RX:/p'
  grep -q "bitrate $BITRATE " <<<"$details" || fail "$IF is not at bitrate $BITRATE"
  [ -z "$FD_DATA" ] || grep -q "dbitrate $FD_DATA " <<<"$details" || fail "$IF is not at FD data rate $FD_DATA"
  grep -q 'state ERROR-ACTIVE' <<<"$details" || fail "$IF is not ERROR-ACTIVE (check termination, bit rate and wiring)"
  command -v candump >/dev/null || fail "candump not found (apt install can-utils)"
  echo "-- candump (2 s):"; timeout 3 candump -n 20 -T 2000 "$IF" || true
fi

# 3. Scan: the raw ids on the bus, then which vendors' codecs hear which ids.
if [ "$DRY" = 1 ]; then
  echo "+ cargo run -q --release --features socketcan --example first_motion -- --can $IF --scan"
else
  echo "-- ids on the bus (count id):"; { timeout 2 candump -L "$IF" || true; } | awk '{split($3, a, "#"); print a[1]}' | sort | uniq -c
  cargo build -q --release --features socketcan --example first_motion
  target/release/examples/first_motion --can "$IF" --scan
fi

# 3b. With a layout: the read-only scan of which drives answer, compared with it (commands no motion; exits non-zero on any difference).
if [ -n "$LAYOUT" ]; then
  if [ "$DRY" = 1 ]; then
    echo "+ cargo run -q --release --features socketcan --bin bus_scan -- --can $IF --layout $LAYOUT --json bus_scan.json"
  else
    cargo build -q --release --features socketcan --bin bus_scan
    target/release/bus_scan --can "$IF" --layout "$LAYOUT" --json bus_scan.json || fail "bus does not match $LAYOUT (see above and bus_scan.json)"
  fi
fi

# 4. The guarded first motion: the example checks the watchdog and e-stop path before anything moves, then moves one joint a small step under a torque cap.
if [ -z "$VENDOR" ]; then echo "OK: link up and scanned; add --vendor V --id N --confirm-first-motion for the first motion (see docs/bench-checklist.md)"; exit 0; fi
cmd=(target/release/examples/first_motion --can "$IF" --vendor "$VENDOR" --id "$ID" "${MOTION[@]}" "${CONFIRM[@]}")
if [ "$DRY" = 1 ]; then echo "+ ${cmd[*]}"; exit 0; fi
"${cmd[@]}"
