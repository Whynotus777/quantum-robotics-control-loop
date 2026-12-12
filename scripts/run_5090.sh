#!/usr/bin/env bash
# One-shot build, test, demo and benchmark run that prints a summary, so a fresh RTX 5090 host can verify the CPU real-time loop in one command.
# This loop is CPU-only; GPU policy work lives in qortex (see README). Usage: scripts/run_5090.sh   (env: JOBS=2 SOAK_SECS=10 OUT=docs)
# Captures (*_output.txt, each headed by host, load and git sha) and loop_reports.jsonl (schema qr.control.loop_report/1) go to $OUT, default target/run_5090.
set -euo pipefail
cd "$(dirname "$0")/.."
command -v cargo >/dev/null || { echo "cargo not found: install Rust from https://rustup.rs" >&2; exit 1; }
JOBS="${JOBS:-$(nproc)}" SOAK_SECS="${SOAK_SECS:-10}" LOG=target/run_5090 OUT="${OUT:-target/run_5090}"
mkdir -p "$LOG" "$OUT"
GIT_SHA="$(git rev-parse --short HEAD 2>/dev/null || echo unknown)"; export GIT_SHA
HOST="host: $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2- | xargs), $(nproc) cores, load $(cut -d' ' -f1 /proc/loadavg), git $GIT_SHA"
REPORTS="$OUT/loop_reports.jsonl"; : > "$REPORTS"
# capture FILE: stdin to $OUT/FILE, headed by the host line, echoed to the terminal.
capture() { { echo "# $HOST"; cat; } | tee "$OUT/$1"; }

step() { printf '\n== %s\n' "$1"; }

step "host"
echo "$HOST, $(rustc --version)"
nvidia-smi --query-gpu=name,memory.total --format=csv,noheader 2>/dev/null | sed 's/^/gpu: /' || true

step "build (release)"
cargo build -j"$JOBS" --release --all-targets 2>&1 | tail -1

step "fmt + clippy"
cargo fmt --check && cargo clippy -j"$JOBS" --all-targets -- -D warnings 2>&1 | tail -1

step "tests (release, serial: several tests measure wall-clock timing)"
cargo test -j"$JOBS" --release --all-targets -- --test-threads=1 2>&1 | tee "$LOG/tests.txt" | grep -E 'FAILED|panicked' || true
cargo test -j"$JOBS" --release --doc 2>&1 | tee -a "$LOG/tests.txt" | grep -E 'FAILED|panicked' || true
read -r passed failed < <(awk '/^test result:/ {p+=$4; f+=$6} END {print p+0, f+0}' "$LOG/tests.txt")

step "demo (3 s at 500 Hz, then 1000 Hz)"
cargo run -j"$JOBS" -q --release --bin control_loop_demo -- --seconds 3 --jsonl "$REPORTS" | capture demo_output.txt
cargo run -j"$JOBS" -q --release --bin control_loop_demo -- --seconds 3 --hz 1000 --jsonl "$REPORTS" | tee -a "$OUT/demo_output.txt"

step "step response"
cargo run -j"$JOBS" -q --release --example step_response -- --jsonl "$REPORTS" | capture step_response_output.txt | sed -n '/Response metrics/,/final value/p'

step "jitter soak (${SOAK_SECS} s)"
cargo run -j"$JOBS" -q --release --example jitter_soak -- --seconds "$SOAK_SECS" --jsonl "$REPORTS" | capture soak_output.txt || echo "soak: loop e-stopped (see above)"

step "benchmarks"
cargo bench -j"$JOBS" 2>&1 | capture bench_output.txt | grep 'ns/iter'

step "summary"
echo "tests: $passed passed, $failed failed (logs in $LOG/)"
grep -E 'overruns' "$OUT/soak_output.txt" | sed 's/^/soak: /'
[ "$failed" -eq 0 ]
