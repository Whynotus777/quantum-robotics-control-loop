# Bench bring-up: three ODrives, first power-on

One page, run in this order from the repo root with the drives on can0 (1 Mbit/s, node ids 1, 2, 3). Nothing here has run on real hardware; every behaviour named is one the code has and CI exercises against the simulated drive. Do the "Before power" steps of `docs/bench-checklist.md` first, with the hardware e-stop in reach.

## Commands

1. `cargo build --release --features socketcan --bins`
2. `scripts/can_bringup.sh --if can0 --bitrate 1000000` must end ERROR-ACTIVE.
3. Layout with index homing on all three axes, then lint it (no bus needed):
   `sed 's/torque=1$/torque=1 home=index home_timeout=20/' layouts/odrive-3-bringup.layout > /tmp/odrive-3-index.layout`
   `target/release/control_loop_demo --layout /tmp/odrive-3-index.layout`
   Pass: `layout /tmp/odrive-3-index.layout: ok`, the plan, `status            : ok (exit 0)`. Fail: `layout ...: refused: <reason>` and `status            : refused (exit 2)`.
4. Firmware gate and endpoints lint, nothing moves:
   `target/release/commission --can can0 --layout /tmp/odrive-3-index.layout --endpoints bundled --dry-run --json /tmp/dry.json`
   Pass: `scan`, `firmware` and `endpoints` show `pass` and the run ends `status            : pass (exit 0)`. The firmware stage passes only for firmware 0.6.12 or 0.6.12-1 (both report 0.6.12), read with Get_Version from each node. Fail: `firmware ... fail` (another release, or no Get_Version reply) or `endpoints ... fail` (file for other firmware or hardware), `status            : fail (exit 1)`, nothing configured; an unreleased build, a missing or extra node or a drive error is `scan ... fail`, `status            : refused (exit 2)`. Per-drive reasons are in `/tmp/dry.json` (the `joints` of each stage).
5. Full commissioning in one run (it asks for a typed y before anything moves, then runs the index search, the low-clamp jog, the host-silence proof and the safe-stop drill, then asks you to press the hardware e-stop):
   `target/release/commission --can can0 --layout /tmp/odrive-3-index.layout --endpoints bundled --verify-estop --json /tmp/commission.json`
   Stages in order: `scan`, `firmware`, `configure` (writes the watchdog), `confirm`, `index`, `jog`, `host_silence`, `safe_stop`, `estop`. Defaults: 0.2 N m torque cap, a stop if a joint strays 0.5 rad, index search limit 20 s per axis (`home_timeout` in the layout).
   - `index` pass: each axis turned until its encoder index, then idled. Fail: timeout, axis error or bus error; the axis is set idle, `jog`, `host_silence` and `safe_stop` show `skipped`, `status            : fail (exit 1)`.
   - `jog`, `host_silence`, `safe_stop` pass: each joint moves at most 0.05 rad, the drive's watchdog stops it when the host goes silent, and the coordinated stop decelerates within 5 rad/s^2. Fail: the stage reads `fail` with the failing joint in the JSON.
   - `estop`: after the drill the prompt says to press the e-stop within 15 s. Pass: every drive goes silent for 500 ms or reports DC_BUS_UNDER_VOLTAGE (0x200). Fail: a drive keeps beating, a drive was never heard, you did not confirm, or another error code arrived; `status            : fail (exit 1)`. Power the drives back up afterwards. Without `--verify-estop` the stage is absent.
6. Loop run, still low, with the index search first: `target/release/control_loop_demo --can can0 --odrive 1,2,3 --index-layout /tmp/odrive-3-index.layout --seconds 5 --max-torque 1`
   Pass: `index homing      : ok` then a run ending `bring-up summary  : nodes seen 3/3, heartbeats lost 0, axis errors 0, ...`. Fail: `index homing      : joint N: <reason>; the axis was set idle` and `status            : fail (exit 1)`; a layout whose ids are not 1, 2, 3 exits 2.
7. Add `--odrive-arm` only after step 6 ran clean. A clamp above 5 is refused with exit 2 unless `--bringup-allow-limits` is given. Type `stop` to e-stop the drives mid-run.

## Open hardware questions

- Which ODrive model and hardware version: the vendored endpoint files cover Pro (4.4.58), S1 (5.2.0) and hardware 6.1.0, 6.2.0, 7.0.0 at firmware 0.6.12-1 only (`vendor/odrive/README.md`).
- Does the real drive return to idle after a successful ENCODER_INDEX_SEARCH (0.6.x is closed source; the rule follows the 0.5.x source chain [state, IDLE])? How long does the search take, and which way does it turn?
- Does your e-stop circuit make the drive go silent, or report an undervoltage first, and does it cut the logic supply too? The check accepts either.
- The step 3 layout homes every axis by index: is the encoder index wired on all three? Drop `home=index` from an axis whose encoder has none.
- Any other firmware than 0.6.12 or 0.6.12-1 stops at step 4; it needs its own endpoints file and a deliberate change to the gate.


## Homing stage (between commission and move)

The 'home' stage gives every joint a homed reference before the move, and the move refuses to start more than 0.1 rad from it. The first joint that cannot home fails the stage and skips everything after it. The JSON stage detail has one line per joint: the method, the position the joint reads afterwards, the offset found and the time taken.

| Drive | Layout | What the stage does |
|---|---|---|
| ODrive | 'home=index' | clears the latched e-stop, runs the encoder-index search, reports the position after it |
| ODrive | 'home=stop' | presses slowly toward the stop at 'home_torque' under the 'home_speed' cap, takes the stop when the joint is below 0.02 rad/s for 'home_dwell' ms (default 250) with its measured current at 80 % of the cap or more (a drive that streams no current is judged on speed alone), backs off 'home_backoff' rad (default 0.05) and takes that as home; it aborts after 'home_travel' rad (default 2) without a stop, at 'home_timeout', or above 1.5 times the torque cap |
| ODrive | 'home=current' | takes the current position |
| CiA 402 | 'home_method=<n>' | mode of operation 6, method n in 0x6098, the power state machine up to Operation enabled, the start bit; waits for homing attained and target reached, fails on the homing-error bit or at 'home_timeout' |

**Current for hard-stop homing.** The Get_Iq endpoint id is read from the firmware's own endpoint file, the same source as the watchdog ids: pass '--endpoints flat_endpoints.json' (downloaded from the drive's firmware, or 'bundled' for the vendored files) and '--nm-per-amp KT' (the motor's torque constant). The file is checked against the version the drive reports. With any ODrive joint on 'home=stop', a missing '--endpoints', a missing '--nm-per-amp', a file for another firmware or a file without 'iq_msg_rate_ms' exits 2 before any motion with the reason; without 'home=stop' the flags are optional.

**One interface per bus.** '--can can0,can1' gives the interfaces in bus order and '--feedback 0x29,0x49;0x701' one feedback list per bus: the layout's joints with 'bus=b' are on the b-th interface, one vendor per bus, any number of buses. Every stage runs on every bus: the bench check on each interface, commissioning once per bus (its report line is prefixed 'bus b'), each joint homing over its own bus, and the move arming each drive over its own bus before streaming through one codec. The move takes the joints grouped by vendor (all ODrive joints then all CiA 402 joints, or the reverse) and refuses a vendor mix whose feedback filters overlap. The report's tracking error is per joint, whatever its bus.

**Search first.** '--search-first' runs the home stage before commissioning's motion drills, so the offset each joint reports is its true distance from the power-up position to the index. Stage order is then bench_check, home, commission, move, safe_stop. The drills then move the axes, so the move starts from wherever they are and skips the 0.1 rad proximity check (the homed frame stays valid because the index reference is kept).

Measured current needs the drive to stream Get_Iq: the firmware's 'iq_msg_rate_ms' endpoint id (from its flat-endpoint file) goes in 'bringup::Config::iq'.

### Why the offset is not the distance from a cold start

The offset is the change in the joint's reading across the stage: the position after homing minus the position just before it. Commissioning has already run its own index search and its jog and safe-stop drills on the same axes, so by the time the stage runs the joints are not where they started: an ODrive axis is parked at its index by commissioning's search and then moved by the drills, and the stage's second search brings it back, so the offset is the drills' displacement (about -1.04 rad in the simulation), not the distance from an unknown power-up position. A search from a true unknown position would need the stage to run before the commissioning drills or on a freshly powered axis. Until then, read 'position' (the reference the move starts from) as the result and the offset as how far the drills left the axis from it.
