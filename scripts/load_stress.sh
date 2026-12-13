#!/usr/bin/env bash
# Measures the false-trip rate of healthy wall-clock fleet runs while busy loops occupy the host's cores, once per set of demo arguments given, so a detection or real-time setting is judged under the load it will meet and not on a quiet box.
# Usage: scripts/load_stress.sh [-l LOOPS] [-r RUNS] [-s SECONDS] [-a AXES] [-b BUSES] [-c BUSY_CPUS] "DEMO ARGS" ...
#   -c confines the busy loops to a CPU list such as 0-5, leaving the rest for a loop and drives pinned there with --rt-isolated.
#   Example: scripts/load_stress.sh -r 30 "--detect fast" "--detect fast1k --loop-hz 1000 --buses 6"
set -euo pipefail
loops=8 runs=15 seconds=3 axes=24 buses=4 busy_cpus=""
while getopts "l:r:s:a:b:c:" opt; do
  case $opt in
    l) loops=$OPTARG ;; r) runs=$OPTARG ;; s) seconds=$OPTARG ;; a) axes=$OPTARG ;; b) buses=$OPTARG ;; c) busy_cpus=$OPTARG ;;
    *) exit 2 ;;
  esac
done
shift $((OPTIND - 1))
[ $# -gt 0 ] || set -- "--detect fast"
cd "$(dirname "$0")/.."
cargo build -q --release --bin control_loop_demo
pids=()
trap 'kill "${pids[@]}" 2>/dev/null || true' EXIT
pin=()
[ -z "$busy_cpus" ] || pin=(taskset -c "$busy_cpus")
for _ in $(seq "$loops"); do
  "${pin[@]}" timeout $((runs * seconds * $# * 2 + 60)) sh -c 'while :; do :; done' &
  pids+=($!)
done
sleep 1
echo "$loops busy loops (cpus ${busy_cpus:-all}) on $(nproc) cores, load average $(cut -d' ' -f1 /proc/loadavg), $runs runs of $seconds s each"
for demo_args in "$@"; do
  printf '%s: ' "$demo_args"
  # shellcheck disable=SC2086 # the argument string is meant to split into words
  ./target/release/control_loop_demo --sim-odrive fleet-healthy --axes "$axes" --buses "$buses" \
    --runs "$runs" --sim-seconds "$seconds" $demo_args 2>/dev/null
done
