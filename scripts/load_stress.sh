#!/usr/bin/env bash
# Measures the false-trip rate of healthy wall-clock fleet runs while busy loops occupy the host's cores, for each "estimate heartbeat" tolerance pair given, so a detection setting is judged under the load it will meet and not on a quiet box.
# Usage: scripts/load_stress.sh [-l LOOPS] [-r RUNS] [-s SECONDS] [-- AXES BUSES] "1.8 1.8" "2.1 1.8" ...
set -euo pipefail
loops=8 runs=15 seconds=3 axes=24 buses=4
while getopts "l:r:s:" opt; do
  case $opt in l) loops=$OPTARG ;; r) runs=$OPTARG ;; s) seconds=$OPTARG ;; *) exit 2 ;; esac
done
shift $((OPTIND - 1))
if [ "${1:-}" = "--" ]; then axes=$2 buses=$3; shift 3; fi
[ $# -gt 0 ] || set -- "1.8 1.8" "2.1 1.8"
cd "$(dirname "$0")/.."
cargo build -q --release --bin control_loop_demo
pids=()
trap 'kill "${pids[@]}" 2>/dev/null || true' EXIT
for _ in $(seq "$loops"); do
  timeout $((runs * seconds * $# * 2 + 60)) sh -c 'while :; do :; done' &
  pids+=($!)
done
sleep 1
echo "$loops busy loops on $(nproc) cores, load average $(cut -d' ' -f1 /proc/loadavg), $axes axes on $buses buses, $runs runs of $seconds s each"
for pair in "$@"; do
  read -r est hb <<<"$pair"
  printf 'estimate tolerance %s, heartbeat tolerance %s: ' "$est" "$hb"
  ./target/release/control_loop_demo --sim-odrive fleet-healthy --detect fast --axes "$axes" --buses "$buses" \
    --est-misses "$est" --hb-misses "$hb" --runs "$runs" --sim-seconds "$seconds"
done
