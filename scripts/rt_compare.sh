#!/usr/bin/env bash
# Runs the compressed simulated-ODrive soak with and without --rt under background CPU and memory load kept off the loop's CPU (what isolcpus gives), alternating the two modes REPS times, and prints one result line per run so the effect of real-time mode is measured on the box at hand.
# Usage: scripts/rt_compare.sh [SIM_SECONDS=80] [K=4]   env: RT_CPU (default: the last CPU), LOAD_CPUS (default: the first half of the CPUs, like stress-ng --cpu N/2), REPS (default 3), RUN_PREFIX (a command prefix, e.g. a setpriv call granting CAP_SYS_NICE and CAP_IPC_LOCK).
set -euo pipefail
cd "$(dirname "$0")/.."
sim_seconds="${1:-80}" k="${2:-4}"
cpus=$(nproc)
rt_cpu="${RT_CPU:-$(( cpus - 1 ))}" load_cpus="${LOAD_CPUS:-0-$(( cpus / 2 - 1 ))}" reps="${REPS:-3}"
wall=$(python3 -c "print(int($sim_seconds / $k) + 10)")

# CPU pressure from other tenants (10 s average, %); each run waits up to 60 s for it to fall below 25.
psi() { awk '/^some/ { split($2, a, "="); print a[2] }' /proc/pressure/cpu 2>/dev/null || echo 0; }
wait_quiet() { for _ in $(seq 12); do awk "BEGIN { exit !($(psi) < 25) }" && return; sleep 5; done; }

cargo build -q --release --bin control_loop_demo
echo "soak $sim_seconds s simulated at x$k, load on cpus $load_cpus, loop cpu $rt_cpu"
for _ in $(seq "$reps"); do
  for mode in baseline rt; do
    wait_quiet; before=$(psi)
    scripts/stress.sh "$wall" "$load_cpus" & stress=$!
    sleep 1
    flags=(); [ "$mode" = rt ] && flags=(--rt --rt-cpu "$rt_cpu")
    # shellcheck disable=SC2086
    ${RUN_PREFIX:-} target/release/control_loop_demo --sim-odrive soak --sim-seconds "$sim_seconds" --k "$k" "${flags[@]}" 2>/dev/null |
      awk -v mode="$mode" -v psi="$before" '
        /deadline misses/ { pct = $5; sub(/\(/, "", pct) }
        /wake jitter/ { p50 = $8; p99 = $10; mx = $14 }
        /real-time/ { sub(/^ *real-time *: /, ""); detail = $0 }
        END { printf "%-8s host psi %2.0f%%  miss %s%%  jitter p50 %s us  p99 %s us  max %s us   %s\n", mode, psi, pct, p50, p99, mx, detail }'
    pkill -P "$stress" 2>/dev/null || true; kill "$stress" 2>/dev/null || true; wait "$stress" 2>/dev/null || true
    sleep 2
  done
done
