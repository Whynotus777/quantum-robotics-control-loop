# Bring-up runbook: first power-on of a real ODrive on SocketCAN

One page: bus up, the readiness check, then the first jog. Nothing here has been run on real hardware; every behaviour named is exercised only on the in-memory sim and on vcan in CI. The longer procedure and the stop screens are in `docs/odrive-first-power-on.md`; do the "Before power" steps of `docs/bench-checklist.md` first, with the e-stop in reach.

## 0. Day one: one command

```
scripts/day_one.sh --if can0 --layout robot.layout                       # dry run: prints every command and frame, sends nothing
scripts/day_one.sh --if can0 --layout robot.layout --assign 0x<serial>:3  # also shows the node-id frame for a new drive
scripts/day_one.sh --if can0 --layout robot.layout --live                # brings the link up, lists drives by serial, runs readiness without --yes
```

It chains `can_bringup.sh --classic`, `odrive_address enumerate`, `odrive_address assign --dry-run` and `readiness --dry-run` (sections 1 to 3). Nothing moves in either mode and it never sends a node-id assignment: a new drive (node id 0x3f, silent until there is traffic) is given its id by hand with `target/release/examples/odrive_address assign can0 0x<serial> <node>`, then the drive's configuration is saved so the id survives a power cycle. `odrive_address` is tested in CI against simulated drives on vcan; no real drive has answered it yet.

## 1. Host permissions, bus up

Reading and writing a SocketCAN interface needs no root once it is up; bringing it up (`ip link`) does. The loop asks for SCHED_FIFO priority 80 and mlockall, which need real-time limits, or the check's timing item FAILs: put `@dialout - rtprio 95` and `@dialout - memlock unlimited` in `/etc/security/limits.d/qrcl.conf` (log in again, check with `ulimit -r`), or run as root.

```
scripts/can_bringup.sh --if can0 --classic --bitrate 1000000
```

Use `--classic`: without it the script also switches CAN FD on at a 5 Mbit/s data rate, which a classic-only adapter refuses and an ODrive bus does not need. The script sets the bit rate, `restart-ms 0` (a bus-off stays down, so the loop sees a fault instead of a silent auto-restart), a 1000-frame tx queue, brings the link up, and fails unless `ip -details` shows the bit rate and ERROR-ACTIVE; it needs passwordless sudo (`sudo -n`) and `candump` from can-utils, and prints the ids it hears. The adapter type (gs_usb, peak_usb, mttcan) is read from the kernel driver; a serial slcan adapter is not supported by it. `--dry-run` prints the commands only. A bus with no drive on it, or a wrongly terminated one (120 ohm at each end), shows ERROR-PASSIVE or no frames.

**The drive's side.** An ODrive with `can.config.baud_rate` left at 0 (the default) autodetects the rate (firmware 0.6.11 and later) and stays silent, with no heartbeats, until it hears other traffic on the bus: set the rate to 1000000 explicitly with `odrivetool` over USB (the ODrive docs recommend this for any real system), or keep a beacon running while you check, e.g. `cangen can0 -g 100 -I 7FF -L 1` in a second terminal (stop it before the loop runs). An unconfigured drive also sits at node id 0x3f and sends nothing until a node id is assigned (`odrivetool`, USB or CAN): set the ids first, 1, 2, 3 for the bring-up layout. Source: https://docs.odriverobotics.com/v/latest/manual/can-protocol.html.

## 2. Build, layout, node ids

```
cargo build --release --features socketcan --examples --bins
```

Copy `layouts/odrive-3-bringup.layout` and set the `id=` of each `odrive` joint to the node id configured on that drive. To see which ids are really on the bus, run `candump -L can0`: an ODrive node N sends its heartbeat at id `N<<5|1` (node 1 is 0x021, node 2 0x041, node 3 0x061) about every 100 ms. `target/release/bus_scan --can can0 --layout robot.layout` then compares the drives that answer with the layout (read-only queries; it names a missing, extra or wrong-vendor node). The readiness check and `commission` run at the layout's `loop_hz` (500 Hz in the bring-up layout) unless `--hz` is given.

## 3. Readiness check, in this order

```
# 0) Opens no socket and sends nothing: prints each node's heartbeat, feedback and Get_Error ids to look for in candump, what would be sent, and what is still UNKNOWN. Do this against the layout before powering the drives.
target/release/examples/readiness --can can0 --layout robot.layout --dry-run
# a) Nothing moves: listens, asks each node for Get_Error, probes this host's timing, freezes feedback in software.
target/release/examples/readiness --can can0 --layout robot.layout
# b) Same, with the hardware facts you know (see section 5), so they stop reading UNKNOWN.
target/release/examples/readiness --can can0 --layout robot.layout --odrive-model "<model>" --estop-cuts-dc no --encoder-index no
# c) Only after (a) has no FAIL: allow the 0.2 N m safe-stop drill to move the axes. The e-stop must be in reach.
target/release/examples/readiness --can can0 --layout robot.layout --yes --endpoints bundled
# d) Machine-readable output for the log: one JSON object, schema control.readiness/1.
target/release/examples/readiness --can can0 --layout robot.layout --report json > readiness.json
```

Other flags: `--hz N` (loop rate of the drill and the probes, default the layout's `loop_hz`), `--get-error-framing rtr|data` (default `rtr`, see section 4). Exit status 0 only when the first seven items are all PASS, 1 otherwise, 2 for bad arguments or layout. `--endpoints bundled` is the vendored flat_endpoints of firmware 0.6.12-1; any other firmware needs its own `flat_endpoints.json`.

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
target/release/commission --can can0 --layout robot.layout --endpoints bundled --verify-estop   # a person presses the e-stop inside the window (--estop-window SECONDS); run it before raising any torque
```

A stop prints one `JOG_ATTEMPT_FAILED` line with the reason and timing; read it before changing anything. Raise torque only in steps (`--max-torque`; above 5 N m needs `--bringup-allow-limits`).

## 7. StaleSensor investigation: closed (round 92)

The demo's StaleSensor jog stops are closed with the feed/budget fix (exact per-node kernel filters, `f38aff3`, with the read drain) accepted as root cause: 630 demo runs on the attempt counters (25 jobs, run ids 49532174755 to 49545376639) had 0 StaleSensor attempts, and the only 2 failed attempts were DeadlineMisses on a stalled runner (49535768515), retried and passed; the one StaleSensor attempt since was in a test's in-process simulated drive thread (49535655907), not the demo feed.
