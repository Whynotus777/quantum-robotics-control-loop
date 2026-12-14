# First ODrive power-on over CAN

The exact command sequence for the first power-on of real ODrives, building on `docs/bench-checklist.md` (do its "Before power" steps first), and what each safety stop looks like on screen; nothing here has been run on real hardware, and every behaviour named is one the code has and CI exercises on vcan.

## Sequence

1. **Build.** `cargo build --release --features socketcan --bins`
2. **Bus up.** `scripts/can_bringup.sh --if can0 --bitrate 1000000` must end ERROR-ACTIVE (checklist step 4).
3. **Lint the layout, no bus needed.** `target/release/control_loop_demo --layout layouts/odrive-3-bringup.layout` validates the file against the bus budget and prints the plan; it exits 0 when the layout is ok and 2 with `layout ...: refused: <reason>` otherwise. Fix every refusal before power-on. `commission` ends the same way: `status            : pass|fail|refused (exit 0|1|2)`.
4. **Scan and firmware check, nothing moves.** `target/release/commission --can can0 --layout layouts/odrive-3-bringup.layout --dry-run`. It scans the bus and checks firmware, then marks configure, confirm, jog, host silence and safe stop as skipped. Resolve every missing, extra or mismatched node first. Start from `layouts/odrive-3-bringup.layout` (three ODrive axes, ids 1 to 3, 1 N m caps) and change the ids to the drives on the rig. A missing layout file exits 2 with `commission: layout: Invalid(...)` before the bus is opened.
5. **Low-clamp jog.** `target/release/commission --can can0 --layout layouts/odrive-3-bringup.layout --endpoints flat_endpoints.json`. It asks for a typed y before moving. Defaults: 0.2 N m cap (`--max-torque NM` changes it; above 5 N m, or not positive and finite, commission exits 2 with a `limits` failure before touching the bus, unless `--bringup-allow-limits` lifts the cap; `--dry-run` is exempt because nothing moves), a stop if a joint strays 0.5 rad. Without the endpoints file no ODrive parameter is written and host silence cannot be proved. '--endpoints bundled' uses the vendored files of firmware 0.6.12-1 (vendor/odrive/README.md: ODrive Pro, S1 and hardware 6.1, 6.2, 7.0) for the drive's own hardware; any other firmware needs its own file. '--dry-run --endpoints ...' adds an 'endpoints' stage that fails when the file is not the firmware and hardware the drives report. The index search is a Set_Axis_State message, not a flat endpoint, so it needs no id from the file.
6. **Loop run, still low.** `target/release/control_loop_demo --can can0 --odrive 1,2,3 --seconds 5 --max-torque 1` (the three node ids of the layout; the demo drives three joints). Without `--odrive-arm` the demo does not send the closed-loop request. Add `--odrive-arm` only after this runs clean. Without detection settings it uses `--detect default`, which arms the heartbeat and estimate timeouts that count lost heartbeats.
7. **Raise the clamp in steps.** A `control_loop_demo` CAN run is refused with exit code 2 if the clamp is above 5 (same check and same override as commission; a zero, negative or non-finite clamp is always refused).

At the keyboard during a run: type `stop` to end the run and e-stop the drives; type `reset` to ask for the operator reset (after a bus-off it re-enables the bus only once the controller has reported its restart).

## What each stop looks like

Every CAN run ends with one line, for example:

`bring-up summary  : nodes seen 3/3, heartbeats lost 0, axis errors 0, bus-off events 0, operator stops 0, resets 0, deadline misses 0, exit: duration reached`

| Event | Counter | On screen |
|---|---|---|
| Axis error in an ODrive heartbeat | axis errors | the loop e-stops; the `safety` line reads `Estopped (SensorError at cycle N)` |
| Heartbeat silent past the health timeout | heartbeats lost (once per loss) | same `safety` line |
| CAN bus-off | bus-off events (once per event) | same `safety` line; commands stay refused until the restart and a typed `reset`; a reset typed too early prints `bus re-enable after bus-off: refused: the controller has not reported its restart` |
| Typed `stop` | operator stops | `exit: operator stop`, drives e-stopped |
| More than 5 consecutive deadline misses | deadline misses | `exit: e-stop: deadline misses` |

After any stop an ODrive keeps its e-stop latched until its errors are cleared (checklist step 7). Not covered: anything on real hardware.

## Encoder index homing (opt-in, software only)

A joint with 'home=index' in the layout (ODrive only) is meant to be gated on a completed index search: 'Layout::index_joints' gives the joints, 'ODrive::requiring_index' makes the codec send no closed-loop request and turn any position command into an idle request until 'run_index_search' has marked the joint homed. The search requests axis state 6 (ENCODER_INDEX_SEARCH) and counts as done only after the heartbeat showed state 6 and then idle with no error. A timeout (the caller's limit), a nonzero axis error or a bus error sends the axis to idle and leaves it unhomed. Tested against the simulated drive only. Unverified on a real drive: that firmware returns to idle after a successful search (a build that goes straight to closed loop would time out and stay disabled, which is safe but needs a firmware-specific rule), and the search's motion and timing. 'commission' runs the search for every 'home=index' joint after the typed confirmation and before the jog (stage 'index'; a failure skips the jog and drill and exits 1 with the status line). 'control_loop_demo --can IF --odrive N1,N2,N3 --index-layout FILE' runs it before the loop starts (a failure prints 'status            : fail (exit 1)' and exits 1; a layout whose joints are not the --odrive nodes exits 2). The search takes at most 'home_timeout=' seconds (default 10). The demo path is covered by the in-memory tests of the same library call only, not by a vcan run.

## Hardware e-stop check (opt-in)

'commission --verify-estop [--estop-window S]' adds a last stage, 'estop', after the safe-stop drill. It prompts for a typed y (never assumed by --yes), then listens on the bus: every drive must be heard at least once and then either send no heartbeat for 500 ms or report DC_BUS_UNDER_VOLTAGE (0x200) within the window (default 15 s) after the press. A drive still beating, a drive never heard (it cannot be told from one that was already off), another error code, a missing confirmation or a bus failure fails the stage and the run (exit 1). Power the drives back up afterwards. Tested against the simulated drive only; whether a given e-stop circuit makes the ODrive go silent or report an undervoltage first is unverified on hardware.

## Index search end state

The search counts as done when the heartbeat shows state 6 and then idle with no error. Basis: ODrive's open 0.5.x firmware source runs a requested state as the chain [state, IDLE] and goes to idle with an error on a failed step; the 0.6.12 guide says only that the motor turns until the index is found. The 0.6.x firmware is closed source and its docs do not say whether the search sets Procedure_Result, so the rule does not use it. A drive that ends in closed loop instead is not accepted and is sent to idle. Unverified on hardware.
