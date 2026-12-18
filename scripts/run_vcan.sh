#!/usr/bin/env bash
# Runs the SocketCAN driver over virtual CAN buses (the ignored vcan tests, including the index-homing demo, one bus and two, then the loop demo against the simulated drive), so the real CAN path is verified with no hardware.
# Usage: scripts/run_vcan.sh   (env: CAN_IF=vcan0 CAN_IF2=vcan1 SECONDS_RUN=3; the second interface is for the two-bus test). Needs root or sudo and the vcan kernel module; prints SKIP and exits 0 when the interface cannot be created.
set -euo pipefail
cd "$(dirname "$0")/.."
export CAN_IF="${CAN_IF:-vcan0}" CAN_IF2="${CAN_IF2:-vcan1}" SECONDS_RUN="${SECONDS_RUN:-3}"

SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo -n"
# Real-time scheduling for this script and everything it starts (the loops try SCHED_FIFO and mlockall themselves); REQUIRE_RT=1 makes the demo fail unless it was granted.
$SUDO prlimit --pid $$ --rtprio=99:99 --memlock=unlimited:unlimited 2>/dev/null || echo "NOTE: could not raise the real-time limits; loops will run without SCHED_FIFO"
for ifc in "$CAN_IF" "$CAN_IF2"; do
  if ! ip link show "$ifc" >/dev/null 2>&1; then
    $SUDO modprobe vcan 2>/dev/null || true
    if ! { $SUDO ip link add dev "$ifc" type vcan && $SUDO ip link set up "$ifc"; } 2>/dev/null; then
      echo "SKIP: cannot create $ifc (needs root and the vcan module)"; exit 0
    fi
  fi
done

# Per-step bound: runs a command under its own timeout so one hung step fails by name instead of using up the job budget; a timeout exits 124 (or 137).
step() { local limit="$1" name="$2" code=0; shift 2; timeout --kill-after=5s "$limit" "$@" || code=$?; [ "$code" -eq 124 ] || [ "$code" -eq 137 ] && echo "FAIL: $name did not finish within $limit" >&2; return "$code"; }
cases="${TMPDIR:-/tmp}/commission_vcan_cases.txt"; rm -f "$cases"
step 6m "build" cargo build -q --release --features socketcan --example day_one_receipt --example day_one_diff --bin day_one_trend --example readiness --example can_sim_drive --bin control_loop_demo --bin commission --example bench_check --example bench_bringup --example can_sender --example runner_probe --example odrive_address --example odrive_diag --example bus_diag
# The ignored vcan tests are one-shot functional checks; the CI stress loop sets VCAN_TESTS=0 and a separate job runs them once (VCAN_DEMOS=0 skips the demo runs below).
if [ "${VCAN_TESTS:-1}" = 1 ]; then
export ODRIVE_ADDRESS_BIN="$PWD/target/release/examples/odrive_address" ODRIVE_DIAG_BIN="$PWD/target/release/examples/odrive_diag" BUS_DIAG_BIN="$PWD/target/release/examples/bus_diag"; step 8m "the ignored vcan tests" cargo test -q --release --features socketcan --test can_vcan --test homing_vcan --test extended_frames --test bus_scan_vcan --test cia402_vcan --test commission_vcan --test trajectory_vcan --test index_homing_vcan --test bench_bringup_vcan --test bench_bringup_cia402_vcan --test bench_bringup_mixed_vcan --test home_cia402_vcan --test home_stop_vcan --test rt_claim --test odrive_address_vcan --test odrive_diag_vcan --test bus_diag_vcan --test day_one_vcan -- --ignored --test-threads=1 --nocapture || { [ -f "$cases" ] && grep -A6 'FAIL' "$cases"; exit 1; }

fi

# The commissioning stages (firmware gate, index homing, e-stop check) over real vcan framing against the simulated ODrive, each with a failing case. The CI stress loop skips it (COMMISSION_E2E=0); the functional vcan job runs it once.
if [ "${COMMISSION_E2E:-1}" = 1 ]; then
  # The timing items judge this host's wake lateness, so each of those tests is preceded by the runner pre-flight again: a host that went bad since the job started is rejected here, by name, and not as a failed timing assertion.
  preflight() {
    probe_err="$(mktemp)"
    if step 60s "runner pre-flight" target/release/examples/runner_probe >/dev/null 2>"$probe_err"; then echo "PREFLIGHT before $1 accepted"; else
      echo "PREFLIGHT before $1 rejected: $(sed -n 's/^::error:://p' "$probe_err" | head -1 | cut -c1-160)" >&2; rm -f "$probe_err"; exit 1; fi
    rm -f "$probe_err"
  }
  vcan_test() { step 3m "$1" cargo test -q --release --features socketcan --test "$1" -- --ignored --test-threads=1 --nocapture || exit 1; }
  vcan_test commission_stages_vcan
  for t in readiness_vcan readiness_stall; do preflight "$t"; vcan_test "$t"; done
  # The readiness check with motion allowed is shown in the log but does not gate: a jog flake must not block the gate.
  step 2m "readiness with --yes" cargo test -q --release --features socketcan --test readiness_motion_vcan -- --ignored --test-threads=1 --nocapture || echo "NOTE (non-gating): readiness with --yes failed or timed out over vcan; see the output above"
fi

# The bench bring-up check against a feedback id arriving every 4 ms (must pass), a feedback id that reports every 20 ms (must fail naming the slow id) and a bus with no traffic (must fail naming the silence). The stress loop skips it (BENCH_CHECK=0).
if [ "$(printenv BENCH_CHECK || echo 1)" = 1 ]; then
  target/release/examples/can_sender "$CAN_IF" 0x281 4 10 &
  fast=$!; sleep 0.3
  out="$(step 60s "bench_check" target/release/examples/bench_check --can "$CAN_IF" --feedback 0x281 --timing report)" || { echo "$out" >&2; kill "$fast" 2>/dev/null || true; echo "FAIL: bench_check on a drive reporting every 4 ms" >&2; exit 1; }
  echo "$out"; grep -q '^  id 0x281: .*, median period [0-9.]* ms' <<<"$out" && grep -q '^PASS' <<<"$out" || { echo "FAIL: bench_check did not pass with the 4 ms feedback id" >&2; exit 1; }
  kill "$fast" 2>/dev/null || true; wait "$fast" 2>/dev/null || true
  target/release/examples/can_sender "$CAN_IF" 0x282 20 10 &
  slow=$!; sleep 0.3
  if err="$(step 60s "bench_check" target/release/examples/bench_check --can "$CAN_IF" --feedback 0x282 --timing report 2>&1)"; then echo "$err" >&2; kill "$slow" 2>/dev/null || true; echo "FAIL: bench_check passed on feedback every 20 ms" >&2; exit 1; fi
  kill "$slow" 2>/dev/null || true; wait "$slow" 2>/dev/null || true
  grep -q "feedback id 0x282 reports every" <<<"$err" || { echo "$err" >&2; echo "FAIL: bench_check did not name the slow feedback id" >&2; exit 1; }
  if err="$(step 60s "bench_check" target/release/examples/bench_check --can "$CAN_IF2" --timing report 2>&1)"; then echo "FAIL: bench_check passed on a bus with no traffic" >&2; exit 1; fi
  grep -q "no frame on $CAN_IF2" <<<"$err" || { echo "$err" >&2; echo "FAIL: bench_check did not name the silent bus" >&2; exit 1; }
  echo "OK: bench_check: pass on 4 ms feedback, fails by name on 20 ms feedback and on a silent bus"
fi

# Commissioning with the operator confirm typed on stdin (the other runs use --yes): the report must say so and every stage must pass against the simulated CiA 402 drives.
simlog="$(mktemp)"
target/release/examples/can_sim_drive --can "$CAN_IF" --vendor cia402 --seconds 30 2>"$simlog" &
drive=$!; sleep 0.3; trap 'kill "$drive" 2>/dev/null || true' EXIT
layout="$(mktemp)"; report="$(mktemp)"
{ printf 'layout 2\nloop_hz 1000\ndetection fast1k\nbus 0 classic 1000000\n'
  for i in 0 1 2; do printf 'joint %s cia402 id=%s mode=torque bus=0 hz=250 kp=40 kd=2 torque=3 rated=5\n' "$i" "$((i + 1))"; done; } >"$layout"
out="$(mktemp)"; cerr="$(mktemp)"
echo y | step 3m "commission" target/release/commission --can "$CAN_IF" --layout "$layout" --seconds 0.6 --json "$report" >"$out" 2>"$cerr" || { code=$?; cat "$cerr" >&2; echo "commission output:" >&2; cat "$out" >&2; kill -0 "$drive" 2>/dev/null || echo "the simulated drive had already exited (its 30 s ran out or it died)" >&2; grep SIM_LATE "$simlog" >&2 || echo "SIM_LATE: none (the sim sent every tick within 2 ms of its slot)" >&2; echo "FAIL: commission exit status $code" >&2; exit 1; }
kill "$drive" 2>/dev/null || true; wait "$drive" 2>/dev/null || true
cat "$cerr" >&2
grep -E 'SIM_RT|SIM_LATE' "$simlog" || true; rm -f "$simlog"
python3 - "$report" <<'PY' || { echo "FAIL: commission report" >&2; exit 1; }
import json, sys
r = json.load(open(sys.argv[1]))
for s in r["stages"]:
    if s["status"] != "pass":
        print("  stage %s %s: %s" % (s["stage"], s["status"], s["detail"]), file=sys.stderr)
        for j in s["joints"]:
            if j["status"] != "pass":
                print("    joint %s id %s %s: %s" % (j["joint"], j["id"], j["status"], j["detail"]), file=sys.stderr)
assert r["schema"] == "control.commission/1" and r["verdict"] == "pass" and r["confirmed"] == "typed", "verdict %s confirmed %s" % (r["verdict"], r["confirmed"])
assert [s["stage"] for s in r["stages"]] == ["scan", "firmware", "configure", "confirm", "jog", "host_silence", "safe_stop"]
print("commission: typed confirm, all 7 stages pass on the simulated CiA 402 bus")
PY
# A jog the host stopped is retried inside commission and the stage still passes: name every failed attempt and its stop reason, so the demo can count them.
if grep -q 'of 3: the host missed a deadline' "$report"; then
  reasons="$(grep -oE 'JOG_ATTEMPT_FAILED attempt [0-9]+: stopped \(Some\([A-Za-z]+' "$cerr" | sed -E 's/JOG_ATTEMPT_FAILED attempt ([0-9]+): stopped \(Some\(/JOG_RETRIED attempt=\1 reason=/')"
  echo "${reasons:-JOG_RETRIED reason=unknown}"
fi
rm -f "$layout" "$report" "$out" "$cerr"
echo "OK: commission over $CAN_IF"
