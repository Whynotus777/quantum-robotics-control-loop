#!/usr/bin/env bash
# Prints, as markdown, the healthy false-trip rate and the fault-isolation latency of the wall-clock fleet rig under busy-loop load at 500 Hz FAST and 1 kHz FAST_1KHZ, each with and without --rt, so a CI runner (or any host) can publish what real-time scheduling and the 1 kHz loop buy.
# Usage: scripts/real_time_report.sh   (env: RUNS=20 healthy runs per row, SECONDS_RUN=3 s per run, TRIALS=20 isolation trials per fault; the caller raises RLIMIT_RTPRIO and RLIMIT_MEMLOCK so --rt can be granted)
set -euo pipefail
cd "$(dirname "$0")/.."
RUNS=${RUNS:-20} SECONDS_RUN=${SECONDS_RUN:-3} TRIALS=${TRIALS:-20}
cargo build -q --release --bin control_loop_demo
demo=target/release/control_loop_demo
export NO_BUILD=1
declare -a names=("500 Hz, FAST" "500 Hz, FAST, --rt" "1 kHz, FAST_1KHZ" "1 kHz, FAST_1KHZ, --rt")
declare -a args=("--detect fast --buses 4" "--detect fast --buses 4 --rt" "--detect fast1k --loop-hz 1000 --buses 6" "--detect fast1k --loop-hz 1000 --buses 6 --rt")

echo "### Healthy runs tripped under $(nproc) busy loops ($RUNS runs of $SECONDS_RUN s, 24 axes)"
echo
echo "| Setup | Tripped |"
echo "|---|---|"
for i in "${!names[@]}"; do
  out=$(scripts/load_stress.sh -r "$RUNS" -s "$SECONDS_RUN" -l "$(nproc)" -- "${args[$i]}" | tail -1)
  echo "| ${names[$i]} | $(grep -o '[0-9]* of [0-9]* tripped ([0-9.]* %)' <<<"$out") |"
done

echo
echo "### Isolation latency under the same load ($TRIALS trials per fault, all-axes policy, p50 / p99 / max ms, computed bound)"
echo
echo "| Setup | Axis error | Lost estimates | Lost heartbeat |"
echo "|---|---|---|---|"
pids=()
trap 'kill "${pids[@]}" 2>/dev/null || true' EXIT
for _ in $(seq "$(nproc)"); do
  timeout 1800 sh -c 'while :; do :; done' &
  pids+=($!)
done
for i in "${!names[@]}"; do
  row="| ${names[$i]} |"
  for fault in error estimates heartbeat; do
    # shellcheck disable=SC2086 # the argument string is meant to split into words
    cell=$($demo --sim-odrive fleet-estop --axes 24 --fault $fault --trials "$TRIALS" ${args[$i]} 2>/dev/null \
      | sed -n 's/.*latency p50 \([0-9.]*\) p99 \([0-9.]*\) max \([0-9.]*\) ms (bound \([0-9.]*\) ms.*/\1 \/ \2 \/ \3 (bound \4)/p')
    row+=" ${cell:-n/a} |"
  done
  echo "$row"
done
