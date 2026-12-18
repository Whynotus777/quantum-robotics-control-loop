#!/usr/bin/env bash
# Day-one bring-up of a real robot in one command: bus up, ODrive drives found by serial, a read-only health snapshot (odrive_diag for ODrive-only layouts, bus_diag for every vendor), readiness check, nothing moves. Default is a dry run (prints every command and frame, sends nothing); --live does the steps that only read and saves the snapshot JSON, readiness.json and a typed control.day_one/1 receipt (summary.json, written by day_one_receipt) under the artifact directory, also when a step fails.
# Usage: scripts/day_one.sh --if can0 --layout FILE [--assign SERIAL:NODE ...] [--out DIR] [--baseline PREV_SUMMARY_JSON] [--history DIR] [--history-keep N] [--trend-fail] [--live]
# --history DIR archives each live receipt as DIR/<UTC timestamp>-<pid>/summary.json with its bus_diag snapshots, then writes OUT/trend.json (control.day_one_trend/1) over DIR with day_one_trend and prints the trend.
# --trend-fail (needs --history) makes a live run exit 1 when day_one_trend finds a flaky or persistently failed joint in the history, even if this run itself passed.
# --history-keep N (needs --history) evaluates the trend over only the N most recent archived runs; older runs stay archived on disk.
# --assign shows the node-id frame for a new drive (serial from the label or 'odrive_address enumerate'); this script never sends one, run odrive_address assign by hand.
set -uo pipefail
cd "$(dirname "$0")/.."

IF=can0; LAYOUT=layouts/odrive-3-bringup.layout; LIVE=0; OUT=day-one-artifacts; ASSIGN=(); BASELINE=""; HISTORY=""; TREND_FAIL=0; FAIL_ON=any; DIFF_FAIL_ON=any; BOTH_FAIL_ON=""; TREND_FAIL_ON_SET=0; DIFF_FAIL_ON_SET=0; KEEP=""
while [ $# -gt 0 ]; do
  case "$1" in
    --if) IF="$2"; shift 2 ;;
    --layout) LAYOUT="$2"; shift 2 ;;
    --assign) ASSIGN+=("$2"); shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    --baseline) BASELINE="$2"; shift 2 ;;
    --history) [ $# -ge 2 ] || { echo "--history needs a directory" >&2; exit 64; }; HISTORY="$2"; shift 2 ;;
    --trend-fail) TREND_FAIL=1; shift ;;
    --fail-on) [ $# -ge 2 ] || { echo "--fail-on needs any or hardware" >&2; exit 64; }; BOTH_FAIL_ON="$2"; shift 2 ;;
    --diff-fail-on) [ $# -ge 2 ] || { echo "--diff-fail-on needs any or hardware" >&2; exit 64; }; DIFF_FAIL_ON="$2"; DIFF_FAIL_ON_SET=1; shift 2 ;;
    --trend-fail-on) [ $# -ge 2 ] || { echo "--trend-fail-on needs any or hardware" >&2; exit 64; }; FAIL_ON="$2"; TREND_FAIL_ON_SET=1; shift 2 ;;
    --history-keep) [ $# -ge 2 ] || { echo "--history-keep needs a positive integer" >&2; exit 64; }; KEEP="$2"; shift 2 ;;
    --live) LIVE=1; shift ;;
    *) echo "unknown option $1" >&2; exit 64 ;;
  esac
done
[ -f "$LAYOUT" ] || { echo "layout $LAYOUT not found" >&2; exit 64; }
[ -z "$BASELINE" ] || [ -f "$BASELINE" ] || { echo "baseline $BASELINE not found" >&2; exit 64; }
[ -z "$KEEP" ] || [ -n "$HISTORY" ] || { echo "--history-keep needs --history DIR" >&2; exit 64; }
[ -z "$KEEP" ] || [[ "$KEEP" =~ ^[1-9][0-9]*$ ]] || { echo "--history-keep needs a positive integer, got $KEEP" >&2; exit 64; }
[ "$TREND_FAIL" = 0 ] || [ -n "$HISTORY" ] || { echo "--trend-fail needs --history DIR" >&2; exit 64; }
[ -z "$HISTORY" ] || [ ! -e "$HISTORY" ] || [ -d "$HISTORY" ] || { echo "history $HISTORY is not a directory" >&2; exit 64; }
if [ -n "$BOTH_FAIL_ON" ]; then
  case "$BOTH_FAIL_ON" in any|hardware) ;; *) echo "--fail-on needs any or hardware, got $BOTH_FAIL_ON" >&2; exit 64 ;; esac
  [ "$TREND_FAIL" = 1 ] || [ -n "$BASELINE" ] || { echo "--fail-on needs --trend-fail or --baseline" >&2; exit 64; }
  if [ "$TREND_FAIL_ON_SET" = 1 ] && [ "$FAIL_ON" != "$BOTH_FAIL_ON" ]; then echo "--fail-on $BOTH_FAIL_ON conflicts with --trend-fail-on $FAIL_ON" >&2; exit 64; fi
  if [ "$DIFF_FAIL_ON_SET" = 1 ] && [ "$DIFF_FAIL_ON" != "$BOTH_FAIL_ON" ]; then echo "--fail-on $BOTH_FAIL_ON conflicts with --diff-fail-on $DIFF_FAIL_ON" >&2; exit 64; fi
  [ "$TREND_FAIL" = 0 ] || [ "$TREND_FAIL_ON_SET" = 1 ] || FAIL_ON="$BOTH_FAIL_ON"
  [ -z "$BASELINE" ] || [ "$DIFF_FAIL_ON_SET" = 1 ] || DIFF_FAIL_ON="$BOTH_FAIL_ON"
fi
case "$FAIL_ON" in any|hardware) ;; *) echo "--trend-fail-on needs any or hardware, got $FAIL_ON" >&2; exit 64 ;; esac
[ "$FAIL_ON" = any ] || [ "$TREND_FAIL" = 1 ] || { echo "--trend-fail-on needs --trend-fail" >&2; exit 64; }
case "$DIFF_FAIL_ON" in any|hardware) ;; *) echo "--diff-fail-on needs any or hardware, got $DIFF_FAIL_ON" >&2; exit 64 ;; esac
[ "$DIFF_FAIL_ON" = any ] || [ -n "$BASELINE" ] || { echo "--diff-fail-on needs --baseline PREV_SUMMARY_JSON" >&2; exit 64; }
VENDORS="$(awk '$1=="joint" { print $3 }' "$LAYOUT" | sort -u | tr '\n' ' ')"
BUSES="$(awk '$1=="bus" { print $2 }' "$LAYOUT" | tr '\n' ' ')"
step() { echo; echo "== $*"; }

# Receipt state, written to $OUT/summary.json at the end of a live run.
BUS_UP=0; ENUMERATE=null; READY=null; BUSES_JSON=(); IFACES=("$IF"); OK=1
receipt() {
  local args=()
  for spec in "${BUSES_JSON[@]}"; do args+=(--bus "$spec"); done
  for i in "${IFACES[@]}"; do args+=(--interface "$i"); done
  "$RECEIPT" --out "$OUT/summary.json" --layout "$LAYOUT" --bus-up-exit "$BUS_UP" --enumerate-exit "$ENUMERATE" --readiness-exit "$READY" --readiness "$OUT/readiness.json" "${args[@]}" || OK=0
}
# With --baseline, compares this receipt with the earlier one: writes $OUT/diff.json, prints each regression, and fails the run on a regression (1) or an unreadable baseline (2).
compare() {
  local code=0
  "$DIFF" "$BASELINE" "$OUT/summary.json" --fail-on "$DIFF_FAIL_ON" --json > "$OUT/diff.json" || code=$?
  "$DIFF" "$BASELINE" "$OUT/summary.json" --fail-on "$DIFF_FAIL_ON" | grep -E '^(REGRESSED|NO REGRESSION)' | sed "s|^|baseline $BASELINE: |" || true
  echo "saved $OUT/diff.json (exit $code)"
  [ "$code" = 0 ] || exit "$code"
}

# Prints the one-line trend verdict read straight from a trend.json (control.day_one_trend/1): healthy or unhealthy, the window of archived runs evaluated, and the requested --keep (all when none). When any run failed it appends the failed-run count split into timing-only and hardware.
trend_line() {
  local f="$1" healthy window total keep verdict failed timing hardware breakdown=""
  field() { grep -o "\"$1\":[^,}]*" "$f" | head -1 | sed 's/^[^:]*://'; }
  healthy="$(field healthy)"; window="$(field window_size)"; total="$(field total_archived_runs)"; keep="$(field requested_keep)"
  failed="$(field failed_runs)"; timing="$(field timing_only_failures)"; hardware="$(field hardware_failures)"
  verdict=unhealthy; [ "$healthy" = true ] && verdict=healthy
  [ -n "$keep" ] && [ "$keep" != null ] || keep=all
  [ -z "$failed" ] || [ "$failed" = 0 ] || breakdown=", failed runs $failed ($timing timing-only, $hardware hardware)"
  echo "trend: $verdict (window $window of $total archived runs, requested_keep $keep$breakdown)"
}

# With --history, archives this receipt and its bus_diag snapshots under $HISTORY as one run directory named by the receipt's UTC timestamp (sortable) and the pid, then writes $OUT/trend.json over the whole history and prints the trend. A flaky or persistent joint is reported, and fails the run only with --trend-fail; a trend that cannot be computed exits 2.
archive_and_trend() {
  local stamp run code=0
  stamp="$(sed -n 's/.*"timestamp": *"\([^"]*\)".*/\1/p' "$OUT/summary.json" | head -1 | tr -d ':-')"
  run="$HISTORY/${stamp:-$(date -u +%Y%m%dT%H%M%SZ)}-$(date -u +%N)-$$"
  mkdir -p "$run" && cp "$OUT/summary.json" "$run/" && cp "$OUT/readiness.json" "$run/" 2>/dev/null; cp "$OUT"/bus_diag-bus*.json "$run/" 2>/dev/null
  echo "archived $OUT/summary.json as $run/summary.json"
  local win=()
  [ -z "$KEEP" ] || win=(--keep "$KEEP")
  "$TREND" "$HISTORY" "${win[@]}" --fail-on "$FAIL_ON" --json > "$OUT/trend.json" || code=$?
  "$TREND" "$HISTORY" "${win[@]}" --fail-on "$FAIL_ON" || true
  echo "saved $OUT/trend.json (trend exit $code)"
  trend_line "$OUT/trend.json"
  if [ "$TREND_FAIL" = 1 ] && [ "$code" = 1 ]; then
    if [ "$FAIL_ON" = hardware ]; then
      echo "--trend-fail: the history has a flaky or persistently failed joint or a hardware failure"
    else
      echo "--trend-fail: the history has a flaky or persistently failed joint"
    fi
    OK=0
  fi
  [ "$code" != 2 ] || exit 2
}

step "build"
cargo build -q --release --features socketcan --example readiness --example odrive_address --example odrive_diag --example bus_diag --example day_one_receipt --bin day_one_diff --bin day_one_trend || exit 1
READINESS=target/release/examples/readiness; ADDRESS=target/release/examples/odrive_address; DIAG=target/release/examples/odrive_diag; BUSDIAG=target/release/examples/bus_diag; RECEIPT=target/release/examples/day_one_receipt; DIFF=target/release/day_one_diff; TREND=target/release/day_one_trend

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
  [ "$LIVE" = 1 ] && BUSES_JSON+=("$b:$bif:$OUT/bus_diag-bus$b.json:$SNAP_CODE")
done

step "4. what readiness will look at (opens no socket)"
"$READINESS" --can "$IF" --layout "$LAYOUT" --dry-run

step "5. readiness, nothing moves (no --yes)"
if [ "$LIVE" = 1 ]; then
  READY=0; "$READINESS" --can "$IF" --layout "$LAYOUT" --report json > "$OUT/readiness.json" || READY=$?
  cat "$OUT/readiness.json"
else
  echo "+ $READINESS --can $IF --layout $LAYOUT --report json > $OUT/readiness.json"
fi

echo
if [ "$LIVE" = 1 ]; then
  [ "$BUS_UP" = 0 ] || OK=0
  echo "done: fix every FAIL above before docs/bring-up.md section 6"
  receipt
  [ -z "$BASELINE" ] || compare
  [ -z "$HISTORY" ] || archive_and_trend
  [ "$OK" = 1 ] || echo "not ok: see $OUT/summary.json"
  exit "$([ "$OK" = 1 ] && echo 0 || echo 1)"
else
  echo "would write $OUT/readiness.json (control.readiness/1) and $OUT/summary.json (control.day_one/1) on --live"
  [ -z "$BASELINE" ] || echo "would write $OUT/diff.json (control.day_one_diff/1) against baseline $BASELINE on --live"
  [ -z "$HISTORY" ] || echo "would archive $OUT/summary.json into $HISTORY and write $OUT/trend.json (control.day_one_trend/1) over it on --live"
  [ -z "$HISTORY" ] || echo "would print a trend summary line from $OUT/trend.json: trend: healthy|unhealthy (window W of T archived runs, requested_keep all|N)"
  [ -z "$KEEP" ] || echo "the trend would cover only the $KEEP most recent archived runs in $HISTORY (--history-keep $KEEP)"
  [ "$TREND_FAIL" = 0 ] || echo "--trend-fail is armed: a live run would exit 1 if the history in $HISTORY has a flaky or persistently failed joint"
  echo "dry run only: nothing was sent. Re-run with --live to do steps 1, 2, 3 and 5."
fi
