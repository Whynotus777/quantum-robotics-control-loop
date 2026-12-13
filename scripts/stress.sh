#!/usr/bin/env bash
# Background CPU and memory-bandwidth load for real-time measurements (a stress-ng stand-in that needs only coreutils and taskset): one busy worker per listed CPU, alternating a syscall-heavy one (`yes`) and a memory-copy one (`dd`).
# Usage: scripts/stress.sh SECONDS [CPU_LIST]   (CPU_LIST like 0,1,2 or 0-6; default every CPU). Blocks until the workers exit.
set -euo pipefail
seconds="${1:?usage: stress.sh SECONDS [CPU_LIST]}"
cpus="${2:-0-$(( $(nproc) - 1 ))}"

for cpu in $(python3 -c 'import sys
for part in sys.argv[1].split(","):
    lo, _, hi = part.partition("-")
    print(*range(int(lo), int(hi or lo) + 1))' "$cpus"); do
  if (( cpu % 2 )); then
    taskset -c "$cpu" timeout "$seconds" dd if=/dev/zero of=/dev/null bs=16M status=none &
  else
    taskset -c "$cpu" timeout "$seconds" yes >/dev/null &
  fi
done
wait
