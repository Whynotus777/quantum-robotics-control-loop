# Bring-up runbook: first power-on of a real ODrive on SocketCAN

One page: bus up, the readiness check, then the first jog. Nothing here has been run on real hardware; every behaviour named is exercised only on the in-memory sim and on vcan in CI. The longer procedure and the stop screens are in `docs/odrive-first-power-on.md`; do the "Before power" steps of `docs/bench-checklist.md` first, with the e-stop in reach.

## 1. Bus up

```
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
ip -details link show can0        # state ERROR-ACTIVE, bitrate 1000000
```

(`scripts/can_bringup.sh --if can0 --bitrate 1000000` does the same and waits for ERROR-ACTIVE.) The ODrive's CAN baud rate must be set to 1000000 to match; a bus with no drive on it shows ERROR-PASSIVE or no frames.

## 2. Build, layout

```
cargo build --release --features socketcan --examples --bins
```

Copy `layouts/odrive-3-bringup.layout` and set the `id=` of each `odrive` joint to the node id configured on that drive.

## 3. Readiness check, in this order

```
# a) Nothing moves: listens, asks each node for Get_Error, probes this host's timing, freezes feedback in software.
target/release/examples/readiness --can can0 --layout robot.layout
# b) Same, with the hardware facts you know (see section 5), so they stop reading UNKNOWN.
target/release/examples/readiness --can can0 --layout robot.layout --odrive-model "<model>" --estop-cuts-dc no --encoder-index no
# c) Only after (a) has no FAIL: allow the 0.2 N m safe-stop drill to move the axes. The e-stop must be in reach.
target/release/examples/readiness --can can0 --layout robot.layout --yes --endpoints bundled
# d) Machine-readable output for the log: one JSON object, schema control.readiness/1.
target/release/examples/readiness --can can0 --layout robot.layout --report json > readiness.json
```

Other flags: `--hz 1000` (loop rate of the drill and the probes), `--get-error-framing rtr|data` (default `rtr`, see section 4). Exit status 0 only when the first seven items are all PASS, 1 otherwise, 2 for bad arguments or layout. `--endpoints bundled` is the vendored flat_endpoints of firmware 0.6.12-1; any other firmware needs its own `flat_endpoints.json`.

## 4. Reading the output

`PASS`: proved on this bus just now. `FAIL`: do not run the loop; the detail line names the node and the number. `UNKNOWN`: not proved either way, listed with the assumption the check makes meanwhile. Order of the items:

| Item | PASS means | A FAIL usually means |
|---|---|---|
| loop timing against the preflight thresholds | idle 1 kHz probe: at most 1% of wakes over 10 us late, none over 1 ms, SCHED_FIFO granted (it runs first, before anything else of the check) | no real-time scheduling (run as root or with CAP_SYS_NICE and rtprio), a busy host, a stall; the line says load average and threads |
| heartbeat and axis state | every node sent heartbeats, Axis_Error is 0 (decoded by name otherwise), state Idle or ClosedLoop | wrong node id or baud rate, an axis error |
| drive error fields (Get_Error) | every node answered with Active_Errors and Disarm_Reason both 0 | "no reply": the drive never answered the request. The docs specify an RTR request; if no drive answers, rerun with `--get-error-framing data` and record which one answers |
| encoder feedback rate and age | each node at 20 Hz or more, gaps and age under 50 ms | encoder message rate disabled (ODrive default is 10 ms), a dead feed |
| drive keeps sending | every node sent a heartbeat and feedback up to the end of the listen | "the drive side is silent": the drive, bus or power stopped; "heartbeats continue but feedback has been silent": encoder stream lost |
| safe stop within its decel limit | needs `--yes`; the drill stopped within 5 rad/s^2 | the stop was too hard or too slow; otherwise UNKNOWN "not run" |
| watchdog trips when feedback stops | after a software freeze of feedback, the loop's watchdog latched StaleSensor within its timeout and commanded zero | no live feedback to freeze |

The drive's own reaction to host silence is not in this list: `commission` proves it (stage `host_silence`).

## 5. What Abdul must supply

These are inputs, never guessed; each prints UNKNOWN until set, with the safe assumption in the output.

- **ODrive model and firmware version** (`--odrive-model`): the codec and the bundled endpoints target firmware 0.6.x (0.6.12-1 vendored). The firmware is also read from the drive by `commission`.
- **Whether the e-stop cuts DC power** (`--estop-cuts-dc yes|no`): until known the check relies only on the commanded stop. `commission --verify-estop` is what tests it, with a person pressing the button.
- **Encoder index wiring** (`--encoder-index yes|no`): until known no index search or homing is relied on.

## 6. After readiness is clean: first jog

```
target/release/commission --can can0 --layout robot.layout --endpoints bundled --dry-run    # scan and firmware, nothing moves
target/release/commission --can can0 --layout robot.layout --endpoints bundled              # asks for a typed y, then the 0.2 N m jog, host silence, safe stop
```

A stop prints one `JOG_ATTEMPT_FAILED` line with the reason and timing; read it before changing anything. Raise torque only in steps (`--max-torque`; above 5 N m needs `--bringup-allow-limits`).
