#!/usr/bin/env bash
# Runs the SocketCAN driver over virtual CAN buses (the ignored vcan tests, one bus and two, then the loop demo against the simulated drive), so the real CAN path is verified with no hardware.
# Usage: scripts/run_vcan.sh   (env: CAN_IF=vcan0 CAN_IF2=vcan1 SECONDS_RUN=3; the second interface is for the two-bus test). Needs root or sudo and the vcan kernel module; prints SKIP and exits 0 when the interface cannot be created.
set -euo pipefail
cd "$(dirname "$0")/.."
export CAN_IF="${CAN_IF:-vcan0}" CAN_IF2="${CAN_IF2:-vcan1}" SECONDS_RUN="${SECONDS_RUN:-3}"

SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo -n"
for ifc in "$CAN_IF" "$CAN_IF2"; do
  if ! ip link show "$ifc" >/dev/null 2>&1; then
    $SUDO modprobe vcan 2>/dev/null || true
    if ! { $SUDO ip link add dev "$ifc" type vcan && $SUDO ip link set up "$ifc"; } 2>/dev/null; then
      echo "SKIP: cannot create $ifc (needs root and the vcan module)"; exit 0
    fi
  fi
done

cargo build -q --release --features socketcan --example can_sim_drive --bin control_loop_demo
cargo test -q --release --features socketcan --test can_vcan --test homing_vcan --test extended_frames --test bus_scan_vcan --test cia402_vcan -- --ignored --test-threads=1

# The same loop against each vendor's simulated drive: the vendor-neutral layout, CubeMars AK (MIT mode) and MyActuator RMD-X.
for vendor in generic ak rmd ak-servo cia402; do
  # AK servo mode also runs a position, a speed and a torque joint at once (targets 1 rad, -0.5 rad/s and 0.25 rad).
  modes=(); [ "$vendor" = ak-servo ] && modes=(--modes position,velocity,torque)
  target/release/examples/can_sim_drive --can "$CAN_IF" --vendor "$vendor" --seconds $((SECONDS_RUN + 2)) &
  drive=$!; sleep 0.3; trap 'kill "$drive" 2>/dev/null || true' EXIT
  out="$(target/release/control_loop_demo --can "$CAN_IF" --vendor "$vendor" --seconds "$SECONDS_RUN" "${modes[@]}")"; echo "$out"
  kill "$drive" 2>/dev/null || true; wait "$drive" 2>/dev/null || true
  grep -q 'safety *: Running' <<<"$out" || { echo "FAIL: loop did not finish Running over $CAN_IF with $vendor" >&2; exit 1; }
  if [ "$vendor" = ak-servo ]; then
    pos="$(sed -n 's/^final position *: \[\([^,]*\), [^,]*, \([^]]*\)\].*/\1 \2/p' <<<"$out")"
    awk -v p="$pos" 'BEGIN { split(p, v, " "); exit !(v[1] > 0.95 && v[1] < 1.05 && v[2] > 0.2 && v[2] < 0.3) }' \
      || { echo "FAIL: ak-servo joints missed their targets (final position: $pos)" >&2; exit 1; }
  fi
  echo "OK: demo ran over $CAN_IF with the $vendor drive"
done

# The event log over vcan: the CiA 402 demo writes control.events/1 lines, which must parse, carry per-joint telemetry and the drive's state changes on the way to enabled.
target/release/examples/can_sim_drive --can "$CAN_IF" --vendor cia402 --seconds $((SECONDS_RUN + 2)) &
drive=$!; sleep 0.3; trap 'kill "$drive" 2>/dev/null || true' EXIT
log="$(mktemp)"
out="$(target/release/control_loop_demo --can "$CAN_IF" --vendor cia402 --seconds "$SECONDS_RUN" --event-log "$log" --event-hz 50)"; echo "$out"
kill "$drive" 2>/dev/null || true; wait "$drive" 2>/dev/null || true
grep -q 'safety *: Running' <<<"$out" || { echo "FAIL: event-log demo did not finish Running" >&2; exit 1; }
python3 - "$log" <<'PY' || { echo "FAIL: event log" >&2; exit 1; }
import json, sys
lines = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
assert lines, "empty event log"
assert all(l["schema"] == "control.events/1" for l in lines), "foreign schema"
kinds = [l["event"] for l in lines]
telemetry = [l for l in lines if l["event"] == "telemetry"]
assert telemetry, "no telemetry lines"
assert {l["joint"] for l in telemetry} == {0, 1, 2}, "telemetry misses a joint"
assert "state_change" in kinds, "no state change"
for l in lines:
    assert {"cycle", "t_ns", "joint", "position_rad", "velocity_rad_s", "torque_nm", "state"} <= l.keys(), l
print("event log: %d lines, %d telemetry, %d state changes" % (len(lines), len(telemetry), kinds.count("state_change")))
PY
rm -f "$log"
echo "OK: event log written over $CAN_IF parses as control.events/1"

# The coordinated safe stop over vcan: three CiA 402 axes run at speed, axis 0 trips two seconds in, and the demo must bring the other two to rest within the 5 rad/s^2 limit and log it.
target/release/examples/can_sim_drive --can "$CAN_IF" --vendor cia402 --seconds $((SECONDS_RUN + 2)) --fault-joint 0 --fault-after 2.2 &
drive=$!; sleep 0.3; trap 'kill "$drive" 2>/dev/null || true' EXIT
log="$(mktemp)"
out="$(target/release/control_loop_demo --can "$CAN_IF" --vendor cia402 --modes velocity,velocity,velocity --seconds "$SECONDS_RUN" --safe-stop 5 --event-log "$log" --event-hz 50)"; echo "$out"
kill "$drive" 2>/dev/null || true; wait "$drive" 2>/dev/null || true
python3 - "$log" <<'PY' || { echo "FAIL: safe stop" >&2; exit 1; }
import json, sys
lines = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
assert all(l["schema"] == "control.events/1" for l in lines), "foreign schema"
sup = [l for l in lines if l["event"] == "supervisor"]
engaged = [l for l in sup if l["phase"] == "engaged"]
stopped = [l for l in sup if l["phase"] == "stopped"]
assert len(engaged) == 1 and len(stopped) == 1, "supervisor records: %r" % sup
assert engaged[0]["trigger"] == "emergency" and engaged[0]["joint"] == 0, engaged[0]
assert any(l["event"] == "emergency" and l["joint"] == 0 for l in lines), "no emergency record"
telemetry = [l for l in lines if l["event"] == "telemetry"]
before = [l for l in telemetry if l["t_ns"] < engaged[0]["t_ns"] and l["joint"] in (1, 2)]
speed = max(abs(l["velocity_rad_s"]) for l in before)
assert speed > 0.1, "the axes were not moving when the fault came: %r" % speed
took = (stopped[0]["t_ns"] - engaged[0]["t_ns"]) / 1e9
assert took <= speed / 5.0 + 0.3, "stop took %.3f s from %.3f rad/s" % (took, speed)
for joint in (1, 2):
    series = [(l["t_ns"] / 1e9, l["velocity_rad_s"]) for l in telemetry if l["joint"] == joint and l["t_ns"] >= engaged[0]["t_ns"]]
    for (t0, v0), (t1, v1) in zip(series, series[1:]):
        assert (v0 - v1) / (t1 - t0) <= 5.0 * 1.25, "joint %d decelerated too hard: %r -> %r over %.3f s" % (joint, v0, v1, t1 - t0)
    held = [v for t, v in series if t >= stopped[0]["t_ns"] / 1e9 + 0.1]
    assert held and all(abs(v) < 0.05 for v in held), "joint %d did not hold at rest: %r" % (joint, held[-3:])
print("safe stop: emergency on joint 0, rest in %.3f s from %.3f rad/s, decel within 5 rad/s^2, held" % (took, speed))
PY
rm -f "$log"
echo "OK: coordinated safe stop over $CAN_IF"
