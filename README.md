# quantum-robotics-control-loop

[![CI](https://github.com/Whynotus777/quantum-robotics-control-loop/actions/workflows/ci.yml/badge.svg)](https://github.com/Whynotus777/quantum-robotics-control-loop/actions/workflows/ci.yml)

A fixed-rate **sense → control → safety → actuate** loop in Rust, behind hardware traits, with a
safety watchdog that latches an e-stop. It is the first piece of Quantum Robotics' universal
robotics OS. All I/O in this repo is **simulated**; no hardware has been touched.

## Quickstart

```bash
cargo test --all-targets -- --test-threads=1      # 124 tests (serial: some measure wall-clock timing)
cargo run --release --bin control_loop_demo        # 3-joint demo, 500 Hz
cargo run --release --example step_response        # closed-loop step response + metrics
cargo run --release --example jitter_soak -- --seconds 60 --jsonl run.jsonl   # --jsonl works on all three runners
cargo bench                                        # per-cycle micro-benchmarks
scripts/run_5090.sh                                # everything above, with a summary
scripts/run_vcan.sh                                # SocketCAN driver over a virtual CAN bus (needs root; skips otherwise)
```

Requires stable Rust (developed on 1.85; CI uses current stable).

## What the loop does

Cycle `k` is released at the absolute deadline `start + k * period`, so sleep error never
accumulates; the thread sleeps until `deadline - spin_tail` (default 100 µs) and busy-waits the rest.

1. **Sense**: `SensorInput::read()` returns a `Sample<N>` (values, velocities, capture time, sequence number).
2. **Control**: `Controller::step(measured, velocity, target, dt)`. The default is per-joint PD, `u = kp*(target - x) - kd*v`.
3. **Safety**: the `Watchdog` checks sensor freshness, rejects NaN/inf, clamps magnitude and per-cycle change, counts deadline misses.
4. **Actuate**: `MotorOutput::write(command)`, or `emergency_stop()` once if the watchdog has tripped.
5. **Account**: wake-up jitter and execution time go into pre-sized buffers.

The default rate is **500 Hz** (`LoopConfig::default()`, demo `--hz`); it is configurable, e.g. `--hz 1000`. The code enforces no min or max.

## Design

| Module | Role |
|---|---|
| `traits` | `SensorInput<N>`, `MotorOutput<N>`, `Sample<N>`: fixed-size arrays, `IoError` is a `&'static str`, so the path allocates nothing. |
| `controller` | `Controller<N>` trait and `PdController`. |
| `safety` | `Watchdog`, `SafetyConfig`, `EstopReason`. |
| `loop_rt` | `run_loop`, `LoopConfig`, `StopFlag`, `LoopReport`. |
| `stats` | Jitter / execution-time percentiles, overruns, late starts. |
| `can` | CAN joint I/O: `CanSensor`/`CanMotor` over a `FrameBus` and a `JointCodec`; `generic` is the vendor-neutral frame layout, `mem` the in-memory bus, `socket` (feature `socketcan`) the Linux driver. |
| `sim` | Damped-mass joints, simulated sensor, fault and disturbance injection. |
| `telemetry` | Optional tokio consumer fed by `try_send`; samples are dropped, never awaited. |

- **No garbage collector**, so no GC pauses. Per-cycle data are `[f64; N]`; the only growth is the stats `Vec`s, which are pre-sized for the planned cycle count.
- **Compile-time ownership.** `run_loop` takes the sensor, motor, controller and watchdog as exclusive `&mut` borrows with static dispatch.
- **A dedicated thread, not an async runtime**, for predictable wake-ups; tokio is used only for the non-real-time telemetry side task.
- The simulated sensor and motor share the plant through an `Arc<Mutex<..>>`; a real driver would not.

## Hardware path: CAN

```text
run_loop --> CanSensor / CanMotor --> JointCodec (GenericV1 | vendor module) --> FrameBus (SocketBus | MemBus)
                                                                                      |
                                                                                 can0 / vcan0 --> drives
```

The loop is unchanged: `CanSensor` implements `SensorInput` and `CanMotor` implements `MotorOutput`. Build with `--features socketcan` (Linux only; the default build and CI stay portable).

- **Wire format** `can.joint_frame/1`: one classic frame per joint per direction, 11-bit id = layout major (3 bits) | kind (command, feedback, e-stop) | joint (6 bits, up to 64). Command and feedback carry position, velocity and torque as little-endian `i16` counts (1 mrad, 10 mrad/s, 1 mN·m) plus a mode or status byte. All scaling lives in `can/generic.rs`; readers reject any other layout major. The full byte table is in that file's docs.
- **Vendor codecs** implement `JointCodec` (command, e-stop and decode); nothing else changes. `can/odrive.rs` is the first: ODrive CANSimple (Set_Input_Torque, Set_Input_Vel, Set_Input_Pos, Get_Encoder_Estimates, Heartbeat, Estop), with radians converted to turns. A heartbeat with a non-zero `Axis_Error`, or an axis that is not in closed-loop control, becomes a drive fault, so the loop e-stops with `SensorError`. Bring-up is in [ODRIVE.md](ODRIVE.md); try it with `control_loop_demo --can can0 --odrive 0,1,2 --odrive-arm --max-torque 0.2`.
- **Heartbeat and feedback health.** `CanSensor::with_health_timeout` requires a healthy heartbeat from every joint within the timeout, and `with_feedback_timeout` requires encoder estimates from every joint; the demo derives both from `can/detection.rs` (3.5 periods at the ODrive defaults, 350 ms and 35 ms). Silence is only counted while the host is reading: after a loop stall longer than the detection window the silence clocks restart (once per two windows, so repeated stalls cannot hide a dead drive), and the stall is left to the overrun policy instead of being blamed on the drives.
- **Other vendors.** `can/cubemars.rs` is the CubeMars AK series in MIT mode (AK70-10 ranges; packed 16/12/12/12/12-bit position, speed, Kp, Kd and torque frame, enter/exit/zero frames, error flag as a fault; servo mode is `can/ak_servo.rs`, below), `can/myactuator.rs` the MyActuator RMD-X V3 protocol (torque 0xA1, speed 0xA2, position 0xA4, status replies, shutdown 0x80 as the e-stop; 1 degree reply resolution and no fault flags are limits of the protocol). Both are written from the vendors' public manuals, with the manual's example frames as test vectors, and neither has met a real drive. The drive half of each (`DriveSide`) feeds `examples/can_sim_drive --vendor generic|ak|rmd|ak-servo` and the CI vcan job. `JointCodec` stays vendor-neutral: `Mixed` joins two codecs (nest it for three) after checking their receive filters are disjoint, so one `CanSensor`/`CanMotor` can drive ODrive, AK and RMD axes on different buses (`tests/mixed_vendor.rs`).
- **CANopen CiA 402.** `can/cia402.rs` drives industrial servos (`vendor=cia402` in a layout): confirmed SDO configuration of the fixed PDO mapping and the mode of operation (`configure`), NMT start, the power state machine walked from each statusword (shutdown, switch on, enable operation), and cyclic-synchronous position, velocity and torque (CSP, CSV, CST), with a SYNC frame sent once per cycle on each bus by `CanMotor` (`JointCodec::sync_frame`). The e-stop is controlword 0 (disable voltage) with zero targets and the sensor timeout on the SYNC-driven TPDOs is the watchdog, as for the other vendors. A fault is never reset by the host on its own, only by `fault_reset` once the cause is gone, and until Operation enabled the targets are hold values, so enabling cannot jump. Units are fixed (position and velocity 0.1 mrad, torque per mille of the rated torque given at construction) and must match the drive's factor group. `can/sim_cia402.rs` is the simulated drive (object dictionary by SDO, NMT, state machine, injected faults) that `tests/cia402.rs` runs on the stepped bus and `tests/cia402_vcan.rs` on vcan. Not verified on a real drive: object ids follow CiA 301 and 402, and a drive's own communication-loss reaction is device configuration this codec does not set. The scan reads objects 0x1000 and 0x1018 by SDO upload and finds nodes that send a heartbeat. **Host death:** `configure` makes the drive stop itself: it writes the consumer heartbeat time (0x1016, CiA 301 v4.2 section 7.5.2.19) for the host's node 127, an RPDO deadline (0x1400 sub 5, section 7.5.2.35), the abort connection option code 3 = quick stop (0x6007) and quick stop option 6 (0x605A), and `CanMotor` sends the host heartbeat three times per consumer time (`JointCodec::heartbeat_frame`). The deadline, quick stop option and rated torque (0x6076) are optional writes a drive may refuse (reported, not fatal). The layout takes `rated=`, `pos_scale=`, `vel_scale=` and `guard=` per cia402 joint and refuses inconsistent units, limits that overflow the PDO fields, and a cia402 joint on a bus with colliding ODrive or RMD ids. `control_loop_demo --vendor cia402` runs three simulated servos over vcan.
- **Extended ids, echo safety and AK servo mode.** `Frame.extended` marks 29-bit ids; SocketCAN maps it to `CAN_EFF_FLAG`, the simulated bus arbitrates by the on-wire id (a standard frame beats an extended one with the same leading 11 bits), and wire timing charges classic extended frames their longer header. SocketCAN loops a socket's sends to the other local sockets, and an AK command can decode as feedback, so host commands must not come from a separate socket: `SocketBus::open_pair` returns the sensor socket and a `Commander` cloned from it, and `CanMotor` accepts only a `CommandBus` (`Commander`, or a simulated or socketpair bus). `SocketBus` is typed by role (`Interface`, `Commander`, socketpair end), so a separately opened interface socket as a command bus is a compile error (a `compile_fail` doctest guards it), not a runtime panic. `can/ak_servo.rs` is the AK servo protocol (extended id = (mode << 8) | node; current, speed and position commands, periodic status upload). The simulated drive tracks position and velocity targets with its own loop (`tests/ak_servo_tracking.rs`), and the vcan job runs the loop against it (`--vendor ak-servo`, torque mode, which is what the loop sends). `examples/bus_capacity.rs` prints the servo-mode preset.
- **Per-joint loop modes.** Each joint runs torque, velocity or position (`ControlMode`; every codec already encodes all three). `CanMotor::with_modes` makes `write` read each value as N·m, rad/s or rad, `ModeController` applies the PD law only to torque joints and passes the other setpoints through, and the watchdog limits each channel on its own (clamp and slew per mode, seeded from the measured state so the first setpoint does not ramp from zero). `can/sim_drive.rs` is the shared simulated drive for all five vendors, which track a position, a speed and a torque target together in `tests/joint_modes.rs`, `tests/ak_servo_tracking.rs` and, over vcan, `tests/can_vcan.rs`. `control_loop_demo --modes torque,velocity,position,...` sets the modes of a run.
- **Joint and bus layout (version 2).** `layouts/*.layout` is one versioned file listing joints (index, vendor, id, mode, bus, hz, slot, drive model, host PD gains `kp`/`kd` of torque joints, and a `torque`, `speed` or `position` clamp matching the mode) and bus bitrates; `can::layout::Layout` validates it at load against the bus-load limit, the queuing analysis over every cycle of the slot schedule and the 20 ms stop bound, and refuses a bad one with the line, joint or bus and the number that breaks (a rate that is not a whole divisor of the loop, a slot outside its period, a command-driven drive too slow to tell silence from one lost reply, a clamp over the AK model's range, kp on a velocity joint, a typo in a key). A joint at `loop_hz/k` is commanded in every kth cycle, in the slot the file gives or the one that spreads the bus's commands (`can/schedule.rs`); `CanMotor::with_schedule` sends only the due commands and `CanSensor::with_schedule` waits only for the every-cycle joints, so slow joints neither stall the sample nor leave the loop on stale ones (`tests/slot_schedule.rs` tracks position, speed and PD torque targets with slow joints). `Layout::runtime` returns the loop's modes, controller with the joints' gains, watchdog channels, schedule, per-joint AK ranges and servo scales. Each joint also takes calibration (`offset`, `dir`, `min`, `max`: joint = dir * (raw - offset), setpoints clamped to the soft limits, a joint outside them e-stops as a sensor error) and a homing method (`home=current|stop` with `home_dir`, `home_speed`, `home_torque`, `home_timeout`); `calibration.rs` applies the first, and `homing.rs` is the state machine for the second, capped on speed and torque and aborting on a timeout or on a torque over 1.5 times the cap (tested in simulation for each method; not yet wired to a bus loop, and `home=index` is rejected at layout load because no codec reports an encoder index flag). A version 1 file loads as the same layout and `--layout FILE --layout-v2` prints it as version 2. Presets: `mixed-6`, `fd-24x3` and `mixed-rate` (three ODrive and one AK joint at 1 kHz, two AK wrist joints and an RMD gripper at 250 Hz on a classic bus). `control_loop_demo --layout PATH|PRESET` prints the plan (load, peak commands per cycle, worst command response, fault-to-stop per bus). The one-period command deadline is reported, not enforced.
- **Per-cycle telemetry.** Each cycle's cycle latency, bus load and stale-feedback count go to the telemetry channel; `--telemetry-jsonl PATH` writes them as one `control.cycle/1` JSON line each, in the same versioned style as `control.loop_report/1`. Bus load counts every frame as its bus carries it when the motor and sensor are given their buses' budgets (`with_budgets`: exact stuffed length, a CAN FD frame's data phase at the data rate), and as a worst-case classic frame otherwise, which over-reports FD.
- **CAN FD frame length.** `bus_load.rs` counts a CAN FD frame with bit-rate switch in two phases: the header to the BRS bit and the tail from the CRC delimiter at the nominal rate (17 or, with a 29-bit id, 36 header bits, plus 13), and ESI, DLC, data, the 4-bit stuff count, the 17-bit CRC with its 6 fixed stuff bits (`32 + 8 len`) at the data rate. `fd_worst_case_bits_for` bounds the dynamic stuffing (a stuff bit after BRS is at the data rate); `exact_fd_bits` counts the stuff bits a real frame needs, and the simulated bus times FD frames with it. The CRC and stuff-count values do not change the length, so they are not computed. Axes per bus at 1 kHz with ODrive FAST_1KHZ traffic, within 70 %: 4 on classic CAN, 10 on 1 / 5 Mbit/s FD by the worst case and 11 by the exact length of the codec's frames (`cargo run --example bus_capacity`); queuing and the stop bound limit `fd-24x3` to 8.
- **AK models.** `cubemars.rs` has `Model`, the ten columns of the CubeMars driver manual's MIT-mode table (AK10-9, AK60-6, AK70-10, AK80-6, AK80-9, AK80-64, AK80-8, AK45-36, AK45-10, AK40-10: speed and torque ranges, position +-12.5 rad), the reduction ratio from the name and, where this build has seen the vendor's figure, the pole pairs (21 on AK10-9, AK70-10 and AK80-9). `Ak::with_ranges` and `AkServo::with_scales` take one entry per joint, and a layout line picks it with `model=AK60-6` (servo joints of other models need `pole_pairs=`). The servo torque constant stays 1 N*m/A until set, and the manual's own sample code uses other constants for one model than its table (the table is used).
- **Simulated drive.** `can/sim_odrive.rs` is an ODrive node on the in-memory bus: a thread around the sim plant that decodes the host's CANSimple frames and emits encoder estimates (10 ms) and heartbeats (100 ms) with optional jitter, dropped frames and an injectable axis error. It powers up idle, applies torque only in closed loop with torque control, idles on any error, and latches an e-stop until Clear_Errors. `can/scenarios.rs` runs the real loop through the real codec against it; `control_loop_demo --sim-odrive step|soak|heartbeat|axis-error` prints the numbers (`--sim-seconds` and `--k` set the soak length and time compression, default 3600 s and x4). Compression scales the loop rate and node periods by k, inertia by 1/k², damping and the derivative gain by 1/k; it is wall-clock based, so a busy host shows up as deadline misses.
- **Real-time mode.** `--rt` (`rt.rs`) puts the loop thread on SCHED_FIFO (`--rt-prio`, default 80), locks memory with `mlockall`, pins it to `--rt-cpu`, pre-faults the stack and the stats buffers, and sleeps to absolute deadlines with `clock_nanosleep(TIMER_ABSTIME)` plus a short spin. Every step the OS denies logs one `rt_degraded` warning and the run continues; pinning is skipped without SCHED_FIFO because it measured worse. Bring-up and measured numbers: [RT.md](RT.md).
- **Several axes on one bus.** `can/bus_load.rs` computes the worst-case load (frames per second times worst-case stuffed bits, `47 + 8·len + ⌊(33 + 8·len)/4⌋`: 95 bits for a torque command, 135 for an 8-byte frame) and refuses a config over the utilisation limit (default 70 %) with an error that says how many axes or what loop rate would fit; `ODrive::traffic` derives each axis's streams from the codec's own encoders. `can/scenarios.rs` builds `Rig<N>` and `RigConfig`, which runs the check before starting anything, and `control_loop_demo --can ... --odrive ... --bitrate BPS` applies it to a real run. The model is rate arithmetic plus exact bit counts, not an arbitration simulation.
- **Fast fault detection.** Faults reach the host only through the drives' cyclic messages, whose intervals are set per axis (`axis.config.can.heartbeat_msg_rate_ms` and `encoder_msg_rate_ms`, defaults 100 ms and 10 ms; ODrive CAN protocol docs). The heartbeat already carries `Axis_Error`, so the cyclic Get_Error message (0x003) is the same word in an equally long frame and is not used. `Detection` states the periods and how many silent periods count as loss, and gives the worst-case latency of each fault class for a given loop rate: axis error `heartbeat + T`, lost estimates `tolerance × estimate period + 2T`, lost heartbeat `tolerance × heartbeat period + 2T`, with `T` the loop period. `Detection::FAST` (5 ms estimates at 2.1 periods, 6 ms heartbeats at 1.8) guarantees all three under 20 ms at 500 Hz, bus time included, on up to 6 axes per bus. The faster frames are part of `ODrive::traffic`, so the budget check counts them. `--detect default|fast` (with `--est-ms`, `--hb-ms`, `--misses`, or `--est-misses` / `--hb-misses` per stream) selects it in the demo; the drives must be configured to the same intervals (ODRIVE.md section 9b).
- **Several buses.** `can/shard.rs` splits the axes over up to K buses in even contiguous blocks (axes 0.. on bus 0, the next block on bus 1, ...) and checks every bus against the same budget; if the fullest bus does not fit, the config is refused up front with the busiest bus's load and the number of buses that would carry it (24 axes with fast detection at 500 Hz: 7 axes per bus is the limit, so 2 and 3 buses are refused and 4 are needed). `FrameBus::recv_many` lets one `CanSensor` wait on all buses: the in-memory hub uses one condvar and returns frames in the order they were sent across buses (so one bus's backlog cannot hide another's feedback), `SocketBus` does one `ppoll` over up to 8 sockets and serves the ready buses in turn (least recently served first, so a flooded bus 0 costs bus 1 one frame of delay, not its whole backlog). `CanMotor::sharded` sends each joint's command and Estop on its own bus; an e-stop sends every joint's frame, so it reaches every axis on every bus, and the arrival spread between buses is measured. `SimOdrive::spawn_sharded` serves all buses from one thread, so a scheduling stall hits every drive alike, as a stalled host would. Demo: `--buses K` with the `fleet-*` modes, `--policy bus` isolates only the faulted bus, `fleet-plan` prints the assignment and per-bus load. Not done: the multi-bus reader is tested over socketpair descriptors carrying the same frame bytes (`tests/socket_multibus.rs`, built with `--features socketcan`), but has not met a real interface (the two-bus vcan test is ignored without root). Axes are assumed identical, with the same speed on every bus.
- **CAN FD.** The ODrive CAN protocol docs (v0.6.12) say CAN FD works with CANSimple on ODrive Pro, S1 and Micro from firmware 0.6.10 (0.6.12 or newer recommended: 0.6.10 and 0.6.11 could go bus-off with FD frames present), off by default (`can.config.tx_brs = True` sends every message as FD with bit-rate switching, `can.config.data_baud_rate` is marked experimental and must be an integer divisor of 10 Mbit/s, 10 Mbit/s on Pro only, arbitration rate at most 1 Mbit/s). The CANSimple payloads are the same and fit 8 bytes. Because they fit, `bus_load.rs` adds the FD frame-length arithmetic (`BusBudget::fd`: 11-bit id, BRS; arbitration phase about 34 bits at the nominal rate including worst-case stuffing, data phase 32 + 8·len bits plus dynamic stuffing at the data rate, from ISO 11898-1:2015 field sizes via the Linux kernel's frame-length helper) so a plan can be checked, for example 24 axes on 2 FD buses at 1 / 5 Mbit/s. It is planning arithmetic only: `SocketBus`, the in-memory buses and the simulated drive are classic CAN, so no FD measurement exists, and with a faster data phase the arbitration phase (34 bits at 1 Mbit/s) dominates, so FD saves less than the data rate suggests.
- **Fault isolation.** `FaultPolicy::AllAxes` (default) makes any drive fault or lost heartbeat fail the read, so the loop e-stops every axis. `FaultPolicy::AxisGroups` (a group id per joint, for instance one per leg, per arm or per wheel pair) instead isolates only the faulted joint's group: the sensor stops waiting on those joints, the motor sends each of them one Estop and no more torque, and the other groups keep running. Clearing the drives' errors and `JointFaults::clear` brings the group back. Axis errors, lost heartbeats and lost encoder estimates are all contained per group this way; the policy applies to the sensor-side timeouts, not to a stall of the loop itself.
- **Feedback timeout.** `CanSensor::read` waits at most its `timeout` (the demo uses a quarter period) for every joint to report. If one is silent it returns the previous sample unchanged, so the watchdog's sensor timeout trips `StaleSensor`; before any feedback it returns an error (`SensorError`). A drive fault flag is also a read error.
- **E-stop.** `CanMotor::emergency_stop` sends one e-stop frame per joint; further calls do nothing, and `write` refuses until `rearm()`. Drives must latch the e-stop and treat repeats as no-ops.
- **Hot path.** Frames are `Copy` arrays, `SocketBus` uses nonblocking `write` and `ppoll`/`read` on stack buffers, and a read absorbs at most 4 frames per joint. Opening the socket allocates, so it happens before the loop.

### Hardware bring-up

ODrive axes: follow [ODRIVE.md](ODRIVE.md). For any other drive:

1. Wire the drives, set each drive's CAN id from its joint number (`0x100 | kind << 6 | joint`, see the table above) and its bitrate.
2. Bring the interface up: `sudo ip link set can0 up type can bitrate 1000000` (add `txqueuelen 1000`).
3. Check traffic with `candump can0` (from `can-utils`); every joint should send feedback on `0x140 | joint`.
4. Dry run with torque limits low: lower `SafetyConfig::max_command` and `max_delta_per_cycle`, keep the joint free to move, and keep the power cut within reach.
5. Run `control_loop_demo --can can0 --hz 500`; confirm `safety : Running` and a low overrun count, then pull a CAN cable and confirm `Estopped (StaleSensor ...)`.
6. Run with a real-time setup (`--rt`, isolated CPUs; see [RT.md](RT.md)) and watch the `--jsonl` reports and alerts before raising limits.

**First day with real drives:** `scripts/can_bringup.sh --if can0` (gs_usb/candleLight, PEAK or mttcan; `--bitrate`, `--fd-data` or `--classic`) sets the rates, checks the link is ERROR-ACTIVE at them, shows `candump` traffic and scans each vendor's codec for ids; with `--vendor V --id N --confirm-first-motion` it then runs `examples/first_motion.rs` (`can/bringup.rs`): a frozen sensor must trip the watchdog and e-stop exactly once before anything is sent, then one joint moves 0.1 rad under a 0.2 N m cap, with a soft excursion window, and the drive ends e-stopped. With `--layout FILE` it also runs `bus_scan` (`src/bin/bus_scan.rs`, `can/scan.rs`), which commands no motion: it sends only ODrive Get_Version queries, then reports each node's id, vendor, firmware, state and error, the observed bus load, and every node that is missing, extra, of another vendor than the layout says, in error or on firmware outside the endpoint table, writes JSON with `--json FILE`, and exits 1 on any difference. Only ODrive can be asked; AK, RMD and generic drives are seen only while they stream feedback by themselves. The checklist is [docs/bench-checklist.md](docs/bench-checklist.md).

No real drive has been connected yet: the CAN path has been tested over an in-memory bus, and over `vcan0` only where the kernel provides it (`scripts/run_vcan.sh`).

## Plug in your own controller

`Controller<N>` is the seam for a learned policy (for example the `qortex-rs` student policy). The trait is stable:

```rust
use quantum_control_core::Controller;

struct MyPolicy { /* weights, scratch buffers (allocate them up front) */ }

impl<const N: usize> Controller<N> for MyPolicy {
    fn step(&mut self, measured: &[f64; N], velocity: &[f64; N], target: &[f64; N], dt: f64) -> [f64; N] {
        // run inference; the watchdog clamps and slew-limits whatever you return
        [0.0; N]
    }
}
```

Keep `step` bounded in time and allocation-free: an overrun counts as a deadline miss, and enough of them in a row e-stops the loop.

## Emergency stop (as implemented)

The watchdog latches until `Watchdog::reset()`. It trips on:

| Trigger | Condition (defaults) |
|---|---|
| `StaleSensor` | Time since the last *fresh* sample exceeds `sensor_timeout` (**10 ms**). A sample is fresh only if its sequence number changed, so a frozen sensor goes stale. |
| `SensorError` / `MotorError` | `read()` / `write()` returned `Err`. |
| `DeadlineMisses` | More than `max_consecutive_overruns` M (**5**) cycles in a row finished after the next release. |
| `NonFiniteCommand` | The controller produced NaN or infinity. |
| `External` | `Watchdog::trip(EstopReason::External)`. |

**Overrun policy.** From `hold_after_overruns` N (**2**) consecutive overruns until the next on-time cycle, the loop outputs the last safe command (the last one that passed the filter) instead of the fresh one, because a late cycle acts on stale timing; the run then raises an `overrun_hold` alert and the JSONL report carries `held_cycles` and `longest_overrun_streak`. Past M it e-stops, and the e-stop is sent to the motor even when the loop ends on that cycle. `u64::MAX` disables holding; `--hold-after N` and `--max-overruns M` set both on the demo. **Catch-up after a stall.** Releases are absolute, so after a host stall the loop runs the missed cycles back to back. A cycle that starts two or more periods late and follows a write less than half a period earlier skips its command (counted as `coalesced_writes` in the report, summary and JSONL): the burst otherwise queues on the bus ahead of the drives' own frames, and a 40 ms stall at 24 axes on 4 buses starved 18 of them into isolation (a 60 ms stall, all 24). A loop that is slow on every cycle still writes every cycle, and e-stop frames are never coalesced.

On an e-stop the command is zeroed on every channel and `MotorOutput::emergency_stop()` is called **once**; no further writes are made. With `run_after_estop: true` (default) the loop keeps cycling to the end of its duration; with `false` it exits at the e-stop. In normal operation commands are clamped to `±max_command` (5.0) and `max_delta_per_cycle` (1.0).

## Verification

249 tests (plus 7 more with `--features socketcan`: 5 over real descriptors and 2 AK servo tracking, and 6 ignored vcan tests run by CI and `scripts/run_vcan.sh`), all passing locally and in CI:

| Suite | Tests | What it checks |
|---|---|---|
| `tests/control_loop.rs` | 8 | Worked examples and end-to-end runs on the simulated plant: PD law, clamping, e-stop latching, stats percentiles, convergence at 500 Hz, e-stop on a frozen or failing sensor. |
| `tests/mock_loop.rs` | 17 | Scripted I/O with exact assertions: e-stop exactly once, writes stop afterwards, error paths, a controller slower than the period tripping the deadline-miss e-stop, NaN/inf never written, stop flag, full telemetry channel never stalls the loop, sensor stall and acquisition latency shorter vs longer than the timeout, and a property test over the freeze point. |
| `tests/properties.rs` | 12 | `proptest` properties: limits always hold, latching, stale threshold, deadline-miss reference model, reset, PD formula, stats ordering. |
| `tests/boundaries.rs` | 4 | Exact `>` vs `>=` boundaries. A manual mutation check on a scratch copy showed two comparison flips going undetected; these tests kill them. |
| `tests/scenarios.rs` | 10 | 6-joint arm with disturbance and fault injection (below). |
| `src/report.rs`, `src/alerts.rs`, `src/can/generic.rs` | 17 | JSONL report round trip (every field, nulls, escaping), host-file parsing, fsync append, one test per alert rule, and the CAN frame codec: documented bytes, round trips within half a count, saturation, rejected foreign frames. |
| `src/can/odrive.rs` | 16 | ODrive golden frames: Set_Axis_State and Set_Input_Vel bytes from the ODrive docs, Set_Input_Torque, Set_Input_Pos, Estop and Set_Controller_Mode from the documented field tables, the docs' candump heartbeats, error-bit heartbeats, non-finite estimates, ignored foreign frames, node-id validation, Clear_Errors and arm frames, and the drive-side decode and encode used by the simulator. |
| `tests/no_alloc.rs` | 5 | A counting global allocator over whole ticks in steady state (wake-up, sense, control, safety, actuate, accounting): zero allocations on the simulated plant, through the ODrive codec and in-memory bus, with telemetry attached, and for 12 axes through fault detection and per-group isolation of a dying estimate feed. |
| `src/can/detection.rs` | 3 | The bound formulas, a slower loop stretching every bound, and the timeouts covering a tick of granularity at the rates used. |
| `src/can/bus_load.rs` | 14 | Worst-case frame lengths against the standard formula, exact stuffed length between the unstuffed and worst-case bounds, runs of equal bits costing stuff bits, the meter's counts, a fitting config, a rejected one with its suggested axes and rate (which then do fit), and the inclusive limit. |
| `src/can/shard.rs` | 5 | Even contiguous assignment, spare buses unused, one bus equal to the plain budget check, a refusal that names the buses it needs (24 axes on 2 buses), and the case where no bus count helps. |
| `tests/fleet.rs` | 19 | 12 axes at 500 Hz refused on 1 Mbit/s with the documented message, 6 axes refused on 500 kbit/s, measured load under the computed worst case and frame rates matching the rates, all-axes e-stop reaching every axis within 5 ms of each other, group isolation stopping only the faulted half with the loop still running, a contained fault not failing the read, one Estop per isolated axis with no torque, the bus cost of fast detection and the refusals it causes, no false trips on a healthy bus, every fault class (axis error, lost estimates, lost heartbeat) seen inside its bound and contained per policy, silent feedback contained per joint, and a stalled loop not blamed on the drives. |
| `tests/overrun_policy.rs` | 8 | The N-hold / M-e-stop policy on the watchdog (thresholds, recovery, disabled, latched) and in the loop with injected slow ticks, on the sim plant and against the simulated ODrive: held commands equal the last safe one, the alert and JSONL fields appear, the e-stop reaches the motor and the drive. |
| `src/rt.rs` | 6 | Real-time mode: denied steps are reported and never fatal, pinning skipped without SCHED_FIFO, pinning restricts the CPU mask, the absolute sleep wakes at the deadline and not before, a past deadline returns at once, thread CPU time counts work but not sleep. |
| `src/step.rs` | 2 | Rise, overshoot and settling metrics of a known trace, and no rise time for a response that never rises. |
| `tests/can_bus.rs` | 10 | CAN sensor and motor over the in-memory bus: fresh samples, read timeout returning a stale sample, drive fault, ignored foreign frames, one torque frame per joint, idempotent e-stop, the loop running clean, and feedback that stops tripping `StaleSensor` with one e-stop frame per joint, and an ODrive axis error in a heartbeat tripping the same e-stop. |
| `src/can/cubemars.rs`, `src/can/myactuator.rs` | 18 | AK: the manual's special frames, `pack_cmd` midpoint and saturation vectors, `unpack_reply` decoding, mode mapping, error flag, quantisation round trips. RMD-X: the protocol document's torque, speed and position command examples and its status replies byte for byte, id validation, round trips. |
| `tests/mixed_vendor.rs` | 3 | The real loop over ODrive, AK and RMD drives on three buses, each answered in its own protocol; a silent bus e-stops and every vendor receives its own e-stop frame; overlapping codecs are rejected. |
| `tests/fifo_sim.rs` | 2 | The simulated bus against the queuing analysis for classic 4 axes per bus and FD 8 per bus, in both host transmit orders (by id, host FIFO). |
| `tests/sim_odrive.rs` | 8 | The simulated drive (idle until armed, axis error and Clear_Errors, latched Estop, rates and drops), then the loop through the ODrive codec: step response against the direct-sim path, a compressed soak with jitter and lost frames, heartbeat-loss e-stop with latency, axis-error e-stop with latency. |
| `tests/socket_multibus.rs` | 5 | The multi-bus SocketCAN path over socketpair file descriptors (needs `--features socketcan`): a read takes the frame of whichever bus has one and times out when none does, a sharded sensor and motor use each joint's own bus, a flooded bus 0 delays bus 1's frame by one frame instead of its backlog, a deep backlog on one bus does not keep a read from a complete sample, and a frame carries the instant it arrived. |
| `tests/deterministic.rs` | 11 | The simulated-time gate: every fault class under 20 ms and inside its computed bound at 12 / 2, 12 / 4 and 24 / 4 under both policies with exactly the policy's axes stopped, healthy runs never tripping and never above the computed bus load, a seed repeating its figures exactly, a 50 and 80 ms start-up backlog isolating nothing, a second loop stall inside the grace window isolating nothing, a dead drive behind a backlog isolated within its bound, and a 40 and 60 ms host stall isolating nothing (catch-up commands coalesced), and drives with assumed firmware noise and frames up to 4 ms late tripping nothing under FAST but tripping under a single 1.8 tolerance, and 24 axes on 6 buses at 1 kHz inside their bounds. |
| `tests/can_vcan.rs` | 6 (ignored) | The same path over a real SocketCAN socket on `vcan0`; run by `scripts/run_vcan.sh`. |
| `tests/joint_modes.rs`, `tests/mode_limits.rs` | 8 | Torque, velocity and position joints together on all five vendors tracking within stated tolerances, the PD law only on torque joints, and per-channel clamp and slew limits with the seeded first setpoint. |
| `tests/ak_servo_tracking.rs` | 2 (`socketcan`) | AK servo position and velocity tracking, in memory and over socketpair descriptors. |
| `tests/layout.rs` | 13 | The three presets validate; a version 1 file migrates and rewrites identically; slow joints spread over distinct cycles and the analysis sees the difference; the runtime types carry modes, gains, limits, schedule and per-joint AK ranges and servo scales; refusals for version, rate, divisor, slot, too-slow command-driven drive, wrong-mode clamp or gain, model range, unknown model or field, missing pole pairs, overload (with how many fit), slow detection and periods that never realign; calibration and homing fields reaching the runtime and surviving a rewrite, and their refusals. |
| `tests/bus_scan.rs`, `tests/bus_scan_vcan.rs` | 5 + 1 ignored | The read-only scan on simulated time (match, missing, wrong vendor, extra, unsupported firmware, only Get_Version sent) and, on vcan, the binary against simulated ODrives with its JSON read back. |
| `tests/cia402.rs`, `tests/cia402_vcan.rs` | 11 + 1 ignored | A simulated CiA 402 servo on the stepped bus: confirmed SDO configuration, NMT, the state machine, CST, CSV and CSP, a latched fault and its reset, the e-stop and the sensor watchdog, the layout vendor and the scan's identity read; on vcan, the same drive through SocketCAN and the bus_scan binary. |
| `tests/first_motion.rs` | 2 | In simulation, the guarded first motion moves a joint 0.1 rad and back inside its torque cap, and a joint past its excursion window is e-stopped as a sensor error. |
| `src/calibration.rs`, `src/homing.rs` | 10 | Sign, offset and soft limits in both directions; homing by current position, index and hard stop completing, and each aborting on a timeout or overcurrent. |
| `tests/cycle_telemetry.rs` | 3 | Worst-case bits counted per frame sent, the exact two-rate bits on a CAN FD bus, and one versioned line per cycle with latency, bus load and stale feedback. |
| `tests/slot_schedule.rs`, `src/can/schedule.rs` | 7 | Each cycle sends only the commands due in it, a quarter of a slow joint's commands, a new sample waiting only for the every-cycle joints (against the sample waiting for the slowest without the schedule), a scheduled loop tracking position, speed and PD torque, slot spreading and the hyperperiod. |
| doctest | 1 | The quickstart in the crate docs. |

**Arm scenarios** (plant J = 0.02, b = 0.05, PD kp = 4, kd = 0.4 at 500 Hz: simulation assumptions). Expectations are analytic, not tuned:

- Constant disturbance `d` leaves the steady-state offset `x = target + d/kp`.
- A sinusoidal reference is tracked within the linear-model error bound `A·|1 − H(jω)|` (measured worst error 0.067 rad against an allowed 0.111 rad in one run).
- A push mid-run is absorbed; a disturbance beyond the 5.0 command limit saturates without a fault.
- A frozen sensor or a motor write fault stops the whole arm; after `Watchdog::reset()` and a driver reset the arm converges again.
- A coarse encoder (0.01 rad quantisation) costs at most its resolution.
- A custom stateful PID controller, supplied through the `Controller` trait, removes the disturbance offset that PD alone leaves.

The loop tests use a config that never e-stops on late cycles, so they stay valid on a busy host; the deadline-miss e-stop has its own tests.

## Reports and alerts

`control_loop_demo`, `step_response` and `jitter_soak` take `--jsonl <path>` and append one fsync'd line of schema `control.loop_report/1`: timestamp, event, git sha (`GIT_SHA` at build time), CPU, cores, 1-minute load average, achieved rate, jitter p50/p99/max, execution p99, deadline misses, e-stop reason, held cycles, longest overrun streak, coalesced catch-up commands and (with `--cpu-time`, else null) thread-CPU compute p50/p99/max per tick. Fields are only added within a schema major. Stdout stays human-readable. After each run, `alerts::evaluate` warns on stderr (JSON lines) when jitter p99, execution p99 or the deadline-miss rate pass `AlertRules`; this is separate from the fatal consecutive-overrun e-stop. `TelemetrySample` fields carry units (`position_rad`, `command_nm`).

## Results

`docs/*_output.txt` and `docs/loop_reports.jsonl` are the latest `OUT=docs scripts/run_5090.sh` run, each headed by its host, load and git sha; the blocks below are from an earlier run.

Measured on a shared 8-vCPU cloud VM (Intel Xeon, Linux 6.12, normal scheduler, rustc 1.85.1) that other jobs were using heavily, so wake-up jitter here reflects contention, not the loop. Re-run on your hardware; no real-time guarantee is claimed.

### Compute per tick (thread CPU time, `--cpu-time`)

`CLOCK_THREAD_CPUTIME_ID` read at wake-up and at the end of each tick counts only the time the loop thread computed, so it stays valid on a loaded host where wall-clock "exec" includes blocking and preemption. Measured on the shared 8-vCPU dev box (host load average 5 to 20), 10 s runs; the two clock reads cost about 0.4 µs per tick (plain-sim wall exec p50 0.3 µs without the flag, 1.2 µs with it).

| Path (period) | Wall-clock exec p50 / p99 / max | Thread CPU p50 / p99 / max | CPU p99 / period |
|---|---|---|---|
| Plain sim, 3 joints (2000 µs) | 1.3 / 2.9 / 8.5 µs | 1.2 / 2.7 / 7.3 µs | 0.1 % |
| ODrive codec + simulated drive, x1 (2000 µs) | 561 / 1624 / 5166 µs | 7.7 / 17.0 / 140 µs | 0.9 % |
| ODrive codec + simulated drive, x4 (500 µs) | 185 / 713 / 5849 µs | 6.2 / 14.0 / 70 µs | 2.8 % |

The wall-clock figure over the CAN path is mostly the sensor waiting up to a quarter period for the next 100 Hz estimate, not computing. Compute is far inside the period even at its maximum (140 µs of 2000 µs; 70 µs of 500 µs at x4), so the deadline misses in these runs come from scheduling delay, not from the tick's work. The tick is allocation-free, so there was nothing to optimize in it.

### Several axes on one bus (`--sim-odrive fleet-load|fleet-cpu|fleet-estop`)

Computed worst-case bus load against the load measured on the in-memory bus (exact stuffed bit counts of every frame sent, per simulated second; 70 % limit; estimates 100 Hz and heartbeats 10 Hz per axis). Measured sits 11 to 14 % under the computed figure because real frames stuff fewer bits than the worst case.

| Axes ` loop rate | Bus | Computed worst | Measured | Frames/s measured / expected | Verdict |
|---|---|---|---|---|---|
| 2 ` 500 Hz | 1 Mbit/s | 124.7 kbit/s (12.5 %) | 108.6 kbit/s (10.9 %) | 1219 / 1220 | ok |
| 6 ` 500 Hz | 1 Mbit/s | 374.1 kbit/s (37.4 %) | 323.9 kbit/s (32.4 %) | 3658 / 3660 | ok |
| 12 ` 500 Hz | 1 Mbit/s | 748 kbit/s (74.8 %) | not started | | rejected: at most 11 axes or 458 Hz |
| 12 ` 250 Hz | 1 Mbit/s | 463.2 kbit/s (46.3 %) | 399.2 kbit/s (39.9 %) | 4316 / 4320 | ok |
| 2 ` 500 Hz | 500 kbit/s | 124.7 kbit/s (24.9 %) | 108.6 kbit/s (21.7 %) | 1219 / 1220 | ok |
| 6 ` 500 Hz | 500 kbit/s | 374 kbit/s (74.8 %) | not started | | rejected: at most 5 axes or 458 Hz |
| 6 ` 250 Hz | 500 kbit/s | 231.6 kbit/s (46.3 %) | 200.2 kbit/s (40.0 %) | 2159 / 2160 | ok |
| 12 ` 250 Hz | 500 kbit/s | 463 kbit/s (92.6 %) | not started | | rejected: at most 9 axes or 151 Hz |
| 12 ` 125 Hz | 500 kbit/s | 320.7 kbit/s (64.1 %) | 276.2 kbit/s (55.2 %) | 2820 / 2820 | ok |

Thread CPU time per tick (`fleet-cpu`, meter off, 10 s runs, shared 8-vCPU box, release build; the tick makes zero allocations at every N, tested at 12):

| Axes ` loop rate | CPU p50 | CPU p99 | CPU max | Max / period |
|---|---|---|---|---|
| 1 ` 500 Hz | 6.2 µs | 22.5 µs | 171.6 µs | 8.6 % |
| 2 ` 500 Hz | 6.6 µs | 18.8 µs | 66.6 µs | 3.3 % |
| 6 ` 500 Hz | 7.8 µs | 21.4 µs | 46.3 µs | 2.3 % |
| 2 ` 250 Hz | 6.8 µs | 20.7 µs | 238.2 µs | 6.0 % |
| 6 ` 250 Hz | 8.5 µs | 21.7 µs | 27.4 µs | 0.7 % |
| 12 ` 250 Hz | 10.4 µs | 26.7 µs | 105.6 µs | 2.6 % |

The median grows by about 0.4 µs per axis and the p99 barely moves; the maxima are preemption on the shared box, not axis count. The 500 Hz runs at N = 2 and 6 had 7 and 23 deadline overruns (the policy held 2 and 12 cycles) from that contention; the 250 Hz runs had 1 and 0.

Fault of axis 0 injected at 30 heartbeat phases, 100 ms heartbeats (`fleet-estop`): injection to the Estop frame reaching each drive, over every stopped axis.

| Axes | Policy | Axes stopped | Loop e-stopped | Latency p50 / p99 / max | Arrival skew across axes, max |
|---|---|---|---|---|---|
| 2 | all axes | 2 | 30 of 30 | 48.3 / 98.3 / 98.3 ms | 0.01 ms |
| 6 | all axes | 6 | 30 of 30 | 45.7 / 98.3 / 98.3 ms | 0.04 ms |
| 12 ` 250 Hz | all axes | 12 | 30 of 30 | 48.3 / 98.3 / 98.3 ms | under 0.01 ms |
| 2 | fault's half | 1 | 0 of 30 | 48.3 / 99.0 / 99.0 ms | |
| 6 | fault's half | 3 | 0 of 30 | 48.2 / 98.3 / 98.3 ms | |
| 12 ` 250 Hz | fault's half | 6 | 0 of 30 | 48.2 / 98.2 / 98.2 ms | |

The latency is the heartbeat period, not the loop: a drive reports an error only in its next heartbeat, so the wait is uniform over 0 to 100 ms, and the loop's own reaction plus bus delivery adds under 0.1 ms. Axes are stopped together (skew at most 0.04 ms). To cut the latency, shorten the drives' heartbeat period and budget for it (each 10 ms heartbeat stream costs about 12 kbit/s more worst case per axis than at 100 ms).

### Fast fault detection (`--detect fast`, `fleet-estop --fault error|estimates|heartbeat`)

> **Measured before the 1.8 tolerance, arrival stamping and bus-time bounds** (tolerance 2.5, silence judged at read time, no catch-up coalescing; the "computed bound" columns leave bus time out) Current wall-clock figures at tolerance 1.8 on a real-time runner are in "Real-time rig on a CI runner" below. Not re-run: wall-clock figures move with box load. The current figures are in the deterministic section below.

Bus cost of the faster signals (worst case, 1 Mbit/s, 70 % limit; drives at 10/100 ms estimate/heartbeat versus 5/6 ms; measured is the exact bit count on the in-memory bus):

| Axes ` loop rate | Default rates, computed | Fast rates, computed | Fast rates, measured | Cost of fast |
|---|---|---|---|---|
| 2 ` 500 Hz | 124.7 kbit/s (12.5 %) | 194.0 kbit/s (19.4 %) | 171.0 kbit/s (17.1 %) | +69 kbit/s (+6.9 points) |
| 6 ` 500 Hz | 374.1 kbit/s (37.4 %) | 582.0 kbit/s (58.2 %) | 510.3 kbit/s (51.0 %) | +208 kbit/s (+20.8 points) |
| 12 ` 160 Hz, 10 ms heartbeats | 360.6 kbit/s (36.1 %) | 668.4 kbit/s (66.8 %) | 583.3 kbit/s (58.3 %) | +308 kbit/s (+30.8 points) |
| 12 ` 160 Hz, 6 ms heartbeats | | 776 kbit/s (77.6 %) | not started | rejected: at most 10 axes or 93 Hz |
| 12 ` 200 Hz, 10 ms heartbeats | | 714 kbit/s (71.4 %) | not started | rejected: at most 188 Hz |
| 2 ` 500 Hz on 500 kbit/s | 124.7 kbit/s (24.9 %) | 194.0 kbit/s (38.8 %) | 171.0 kbit/s (34.2 %) | |
| 3 ` 500 Hz on 500 kbit/s | | 291.0 kbit/s (58.2 %) | 256.3 kbit/s (51.3 %) | |
| 6 ` 500 Hz on 500 kbit/s | 374 kbit/s (74.8 %) | 582 kbit/s (116 %) | not started | rejected: at most 3 axes or 93 Hz |
| 6 ` 160 Hz on 500 kbit/s, 10 ms heartbeats | | 334.2 kbit/s (66.8 %) | 292.1 kbit/s (58.4 %) | ok |

Injection to the Estop frame reaching each drive, 30 injection phases per row, release build (all axes: the loop e-stops every axis; fault's half: only the faulted half stops and the loop keeps running). N = 2 and 6 run at 500 Hz with 5/6 ms rates; N = 12 runs at 160 Hz with 5/10 ms rates, the fastest the 70 % limit allows:

| Axes | Fault | Policy | Axes stopped | p50 / p99 / max | Computed bound |
|---|---|---|---|---|---|
| 2 | axis error | all axes | 2 | 3.2 / 6.2 / 6.2 ms | 8.0 ms |
| 2 | axis error | fault's half | 1 | 3.8 / 6.2 / 6.2 ms | 8.0 ms |
| 2 | lost estimates | all axes | 2 | 10.6 / 13.6 / 13.6 ms | 16.5 ms |
| 2 | lost estimates | fault's half | 1 | 10.6 / 13.6 / 13.6 ms | 16.5 ms |
| 2 | lost heartbeat | all axes | 2 | 13.5 / 16.0 / 16.0 ms | 19.0 ms |
| 2 | lost heartbeat | fault's half | 1 | 13.5 / 16.0 / 16.0 ms | 19.0 ms |
| 6 | axis error | all axes | 6 | 3.2 / 6.2 / 6.2 ms | 8.0 ms |
| 6 | axis error | fault's half | 3 | 3.7 / 6.2 / 6.2 ms | 8.0 ms |
| 6 | lost estimates | all axes | 6 | 10.6 / 13.5 / 13.5 ms | 16.5 ms |
| 6 | lost estimates | fault's half | 3 | 10.6 / 13.6 / 13.6 ms | 16.5 ms |
| 6 | lost heartbeat | all axes | 6 | 13.6 / 16.0 / 16.0 ms | 19.0 ms |
| 6 | lost heartbeat | fault's half | 3 | 13.6 / 16.0 / 16.0 ms | 19.0 ms |
| 12 | axis error | all axes | 12 | 7.9 / 15.4 / 15.4 ms | 16.2 ms |
| 12 | axis error | fault's half | 6 | 7.9 / 15.4 / 15.4 ms | 16.2 ms |
| 12 | lost estimates | all axes | 12 | 12.4 / 16.7 / 16.7 ms | 25.0 ms |
| 12 | lost estimates | fault's half | 6 | 12.2 / 16.7 / 16.7 ms | 25.0 ms |
| 12 | lost heartbeat | all axes | 12 | 20.4 / 30.3 / 30.3 ms | 37.5 ms |
| 12 | lost heartbeat | fault's half | 6 | 21.4 / 26.6 / 26.6 ms | 37.5 ms |

In every row the loop e-stopped in 30 of 30 trials under all axes and in none under fault's half, and the Estop frames reached all stopped axes within 0.01 ms of each other. Compare the default rates (about 98 ms worst case for an axis error). With 12 axes on 1 Mbit/s the limit does not allow all three classes under 20 ms: an axis error is seen within 16 ms, lost estimates were seen within 16.7 ms but are only bounded at 25 ms, and a lost heartbeat takes up to 30 ms. Thread CPU per tick with fast rates (meter off, 10 s): 2 axes ` 500 Hz p50 6.6 / p99 19.6 / max 107 µs, 6 axes ` 500 Hz 8.3 / 30.1 / 53.7 µs, 12 axes ` 160 Hz 9.7 / 18.1 / 91.5 µs; zero allocations per tick, including the ticks that detect and isolate a fault (tested at 12 axes).

### Several buses (`--buses K`, `fleet-plan`, `fleet-load`, `fleet-estop --policy all|bus`)

> **Measured before the 1.8 tolerance, arrival stamping and bus-time bounds** (tolerance 2.5, silence judged at read time, no catch-up coalescing; the "computed bound" columns leave bus time out) Current wall-clock figures at tolerance 1.8 on a real-time runner are in "Real-time rig on a CI runner" below. Not re-run: wall-clock figures move with box load. The current figures are in the deterministic section below.

Fast detection (5 ms estimates, 6 ms heartbeats), 500 Hz, 1 Mbit/s buses at 70 %. 7 axes per bus is the limit, so 12 axes need 2 buses and 24 need 4; 24 axes on 2 buses is refused at config time:

```text
bus budget: 24 axes over 2 buses leave 12 on the busiest: 12 axes at 500 Hz need 1164 kbit/s worst case, 116.4 % of a 1000 kbit/s bus; the limit is 70 %. Use at most 7 axes per bus, or a loop rate of at most 93 Hz, or a faster bus; 4 buses of this speed would carry them
```

| Axes on buses | Per bus | Computed worst case per bus | Measured per bus |
|---|---|---|---|
| 12 on 2 | 6 | 582.0 kbit/s (58.2 %) | 510.3 / 508.0 kbit/s (51.0 / 50.8 %) |
| 12 on 4 | 3 | 291.0 kbit/s (29.1 %) | 254.0 to 256.2 kbit/s (25.4 to 25.6 %) |
| 24 on 4 | 6 | 582.0 kbit/s (58.2 %) | 507.7 to 510.3 kbit/s (50.8 to 51.0 %) |

Coordinated e-stop, all-axes policy (any fault e-stops every axis on every bus), 30 injection phases per row, release build. Latency is injection to the Estop frame reaching each drive; "between buses" is the spread of the first Estop arrival per bus. The goal was all three classes under 20 ms max, and it was met in every row:

| Axes / buses | Fault | Axes stopped | p50 / p99 / max | Computed bound | Between buses p50 / max |
|---|---|---|---|---|---|
| 6 / 1 (reference) | axis error | 6 | 3.6 / 7.3 / 7.3 ms | 8.0 ms | |
| 6 / 1 | lost estimates | 6 | 9.6 / 13.6 / 13.6 ms | 16.5 ms | |
| 6 / 1 | lost heartbeat | 6 | 14.0 / 16.1 / 16.1 ms | 19.0 ms | |
| 12 / 2 | axis error | 12 | 3.8 / 8.2 / 8.2 ms | 8.0 ms | 0.00 / 3.13 ms |
| 12 / 2 | lost estimates | 12 | 11.1 / 16.8 / 16.8 ms | 16.5 ms | 0.01 / 3.01 ms |
| 12 / 2 | lost heartbeat | 12 | 13.9 / 19.4 / 19.4 ms | 19.0 ms | 0.00 / 0.03 ms |
| 12 / 4 | axis error | 12 | 3.2 / 11.1 / 12.0 ms | 8.0 ms | 0.01 / 2.78 ms |
| 12 / 4 | lost estimates | 12 | 11.6 / 15.6 / 15.6 ms | 16.5 ms | 0.01 / 0.85 ms |
| 12 / 4 | lost heartbeat | 12 | 13.4 / 16.7 / 16.7 ms | 19.0 ms | 0.01 / 0.90 ms |
| 24 / 4 | axis error | 24 | 4.0 / 9.7 / 11.9 ms | 8.0 ms | 0.03 / 2.45 ms |
| 24 / 4 | lost estimates | 24 | 11.4 / 17.4 / 17.4 ms | 16.5 ms | 0.03 / 4.68 ms |
| 24 / 4 | lost heartbeat | 24 | 13.2 / 15.5 / 16.7 ms | 19.0 ms | 0.02 / 1.57 ms |

In all 30 trials of every row the loop e-stopped and every axis on every bus got its Estop (24 of 24, 12 of 12). The Estop skew across all axes is 0.01 to 0.05 ms at p50. The maxima above the computed bound (and the few-millisecond between-bus maxima) are host scheduling, not the protocol: the box was shared with other jobs (load average 3 to 6 on 8 vCPUs), the bound assumes the loop and the simulated drive threads run on time, and the simulated drives are ordinary threads. The 3 to 4 ms between-bus maxima are single trials where a drive thread woke late.

Group isolation by bus (`--policy bus`: a fault stops only the axes of its own bus; the table is the faulted bus's axes only, and the last column counts trials in which axes of a healthy bus were also stopped):

| Axes / buses | Fault | Faulted bus's axes stopped | p50 / p99 / max | Computed bound | Other buses also stopped |
|---|---|---|---|---|---|
| 12 / 2 | axis error | 6 | 3.8 / 28.3 / 28.3 ms | 8.0 ms | 0 of 30 |
| 12 / 2 | lost estimates | 6 | 10.6 / 13.6 / 13.6 ms | 16.5 ms | 0 of 30 |
| 12 / 2 | lost heartbeat | 6 | 13.6 / 16.0 / 16.0 ms | 19.0 ms | 0 of 30 |
| 12 / 4 | axis error | 3 | 3.8 / 6.3 / 6.3 ms | 8.0 ms | 2 of 30 |
| 12 / 4 | lost estimates | 3 | 11.2 / 13.8 / 13.8 ms | 16.5 ms | 3 of 30 (loop e-stop in 1) |
| 12 / 4 | lost heartbeat | 3 | 13.6 / 16.0 / 16.0 ms | 19.0 ms | 2 of 30 |
| 24 / 4 | axis error | 6 | 4.0 / 7.4 / 7.4 ms | 8.0 ms | 4 of 30 |
| 24 / 4 | lost estimates | 6 | 11.5 / 18.8 / 18.8 ms | 16.5 ms | 6 of 30 (loop e-stop in 1) |
| 24 / 4 | lost heartbeat | 6 | 13.0 / 16.4 / 16.4 ms | 19.0 ms | 1 of 30 |

Limits, stated plainly: in this mode the faulted bus's worst case stays under 20 ms in 8 of 9 rows; the exception is one 28 ms outlier (12 axes on 2 buses, axis error), a late-woken drive thread. The "other buses also stopped" column is the system working as specified on a false alarm: with more drive threads than spare cores, a thread that is not scheduled for more than the detection window (12.5 ms for estimates, 15 ms for heartbeats) looks like a silent drive, and the policy then e-stops that bus's group (and in 2 trials the whole loop). Real drives are timed by hardware, but this is the cost of 5 to 6 ms signalling on a host that stalls: the tighter the detection, the less scheduler noise it tolerates. Healthy 4 s runs with fast detection tripped in 0 of 10 runs at 6 axes / 1 bus, 12 / 2 and 24 / 4 on a quiet box, and in 2 to 6 of 8 runs at 12 / 2 and 24 / 4 while a video-processing job was running on the same machine (6 / 1 tripped in 1 of 14 on the commit before this one, too).

Thread CPU time per tick (release, meter off, 5 s): 6 axes / 1 bus p50 10.9 / p99 49.2 µs, 12 / 2 17.6 / 70.4 µs, 12 / 4 21.7 / 56.8 µs, 24 / 4 26 to 33 / 53 to 102 µs; the tick makes zero allocations at 24 axes over 4 buses, including the ticks that detect and isolate a lost estimate feed (tested). The cost grows with axes (more frames per tick), not with buses.

CAN FD planning (computed only; 1 Mbit/s arbitration, 70 % limit, fast detection, 500 Hz; `fleet-plan --fd-data-bitrate`):

| Axes / buses | Data rate | Per bus | Worst case per bus |
|---|---|---|---|
| 24 / 1 | 5 Mbit/s | 24 | 108.1 %: refused, at most 15 axes per bus |
| 24 / 2 | 5 Mbit/s | 12 | 540.6 kbit/s (54.1 %) |
| 24 / 2 | classic | 12 | 116.4 %: refused |

### Stall tolerance (healthy runs and latency under host load)

> **Measured before the 1.8 tolerance, arrival stamping and bus-time bounds** (tolerance 2.5, silence judged at read time, no catch-up coalescing; the "computed bound" columns leave bus time out) Current wall-clock figures at tolerance 1.8 on a real-time runner are in "Real-time rig on a CI runner" below. Not re-run: wall-clock figures move with box load. The current figures are in the deterministic section below.

What the false trips were, measured with a diagnostic on every trip: 4K-video-soak load on the shared 8-vCPU box, 24 axes on 4 buses. (a) Start-up trips: the rig began judging when 24 estimates had been counted in total, which one fast drive thread can satisfy alone, so the first read missed a bus and the loop e-stopped at cycle 1. (b) Mid-run trips: all the axes of one bus (or of all buses) silent for 12.5 to 16 ms while the loop itself was running on time (about 2 ms between reads), that is, a drive thread that was not scheduled. The host's loop-stall rule (silence only counts while the host is reading) never applied, because the host was not stalled.

What was tried, and what it did:

| Idea | Result |
|---|---|
| Whole-loop stall by monotonic gap between reads | Already present (silence clocks restart after a read gap longer than the detection window). It did not fire in the observed trips: the gap was 2 ms. Now bounded: the restart is granted at most once per two windows, so a loop that keeps stalling cannot hide a dead drive (tested). A lower gap threshold (half a window) was tried and measured: no fewer healthy trips (6 of 90 against 8 of 90) and it only adds detection delay, so it was dropped. |
| Require silence to be specific to one bus or drive before tripping | Not adopted. In the observed trips one bus was silent and the others alive, so it would not have prevented them, and it would stop a total loss of every drive (power or a common-cause failure) from tripping, which is the case that most needs it. |
| Longer tolerance | Not available: stall tolerance and detection latency are the same number. FAST now uses 1.8 periods (9 ms and 10.8 ms) so the guaranteed bound, bus time included, stays under 20 ms; the measured cost is in the deterministic section. |
| Rig fixes (what worked) | Start judging only when every axis has sent an estimate and a heartbeat; one drive thread serves all buses, so a scheduling stall hits all drives alike (as a stalled host would) instead of one random bus at a time. |

Worst-case latency added by the loop-stall grace: when the loop itself stalls for more than one detection window (12.5 ms for estimates, 15 ms for heartbeats at 5/6 ms periods and 2.5 misses; with FAST's 1.8 misses now 9 and 10.8 ms), the silence clocks restart at the first read after the stall, so a drive that died during the stall is tripped one window (12.5 to 15 ms) after the loop resumes. The loop could not have acted during the stall anyway (the e-stop frames come from the same thread), and a second stall within two windows is not forgiven. A drive that is silent while the loop runs on time trips exactly as before.

Healthy 3 s runs that e-stopped (fast detection, 500 Hz, release, 15 to 20 runs per cell; before = 24935fb; after = the rig fixes with a half-window grace threshold, a variant measured and then dropped; the final code is the last row; runs were interleaved; the box was never quiet: another agent's 4K video soak was running throughout, load average in the table). "Start" = e-stop in the first 5 cycles, "mid" = later:

| Axes / buses | Condition (load avg at start) | Before: start / mid | After (variant): start / mid |
|---|---|---|---|
| 12 / 2 | ambient (27) | 1 / 0 of 15 | 0 / 2 of 15 |
| 12 / 4 | ambient (27) | 10 / 2 of 15 | 0 / 2 of 15 |
| 24 / 4 | ambient (27) | 3 / 2 of 15 | 0 / 1 of 15 |
| 12 / 2 | + 8 busy loops (10) | 0 / 0 of 15 | 0 / 1 of 15 |
| 12 / 4 | + 8 busy loops (10) | 6 / 0 of 15 | 0 / 0 of 15 |
| 24 / 4 | + 8 busy loops (10) | 7 / 4 of 15 | 0 / 0 of 15 |
| all three, summed over two runs of 15 each | final code, ambient (17) | | 1 / 1 of 90 (final code) |

Start-up trips went from 27 of 90 to 0 of 90 with the variant (1 of 90 with the final code). Mid-run trips are still there (8 of 90 before, 6 of 90 with the variant, 1 of 90 with the final code, at a different load): a drive thread that is not scheduled for more than the detection window is indistinguishable from a silent drive, and widening the window would break the 20 ms goal. They need real-time scheduling of the drive threads, which this box does not allow (SCHED_FIFO and negative nice are denied), and do not exist with hardware-timed drives.

Injection to the Estop frame, 30 phases per row, release build, final code, load average at the start of each row in the last column (ambient: the video soak). The goal was under 20 ms max at 12 / 2, 12 / 4 and 24 / 4, all-axes and bus-isolation:

| Axes / buses | Policy | Fault | p50 / p99 / max | Load | Other axes also stopped |
|---|---|---|---|---|---|
| 12 / 2 | all axes | axis error | 3.7 / 7.9 / 7.9 ms | 19.1 | |
| 12 / 2 | all axes | lost estimates | 11.6 / 15.9 / 15.9 ms | 19.4 | |
| 12 / 2 | all axes | lost heartbeat | 13.1 / 18.2 / 18.2 ms | 18.8 | |
| 12 / 2 | bus | axis error | 3.8 / 8.0 / 8.0 ms | 18.2 | 0 of 30 |
| 12 / 2 | bus | lost estimates | 11.0 / 15.9 / 15.9 ms | 17.7 | 0 of 30 |
| 12 / 2 | bus | lost heartbeat | 13.7 / 20.0 / 20.0 ms | 17.5 | 0 of 30 |
| 12 / 4 | all axes | axis error | 4.1 / 7.6 / 7.6 ms | 17.2 | |
| 12 / 4 | all axes | lost estimates | 9.9 / 15.1 / 15.1 ms | 17.2 | |
| 12 / 4 | all axes | lost heartbeat | 13.1 / 17.6 / 17.6 ms | 17.1 | |
| 12 / 4 | bus | axis error | 3.7 / 6.6 / 6.6 ms | 17.0 | 0 of 30 |
| 12 / 4 | bus | lost estimates | 12.0 / 16.1 / 16.1 ms | 16.9 | 0 of 30 |
| 12 / 4 | bus | lost heartbeat | 13.4 / 16.8 / 16.8 ms | 17.0 | 0 of 30 |
| 24 / 4 | all axes | axis error | 3.9 / 8.1 / 8.1 ms | 17.2 | |
| 24 / 4 | all axes | lost estimates | 12.3 / 18.3 / 18.3 ms | 17.2 | |
| 24 / 4 | all axes | lost heartbeat | 13.7 / 19.0 / 19.0 ms | 17.3 | |
| 24 / 4 | bus | axis error | 2.5 / 11.0 / 11.0 ms | 17.2 | 0 of 30 |
| 24 / 4 | bus | lost estimates | 11.1 / 13.6 / 13.6 ms | 17.0 | 0 of 30 |
| 24 / 4 | bus | lost heartbeat | 12.2 / 17.8 / 17.8 ms | 16.9 | 3 of 30 |

The goal held in 17 of 18 rows; one is exactly at the line (12 axes on 2 buses, bus isolation, lost heartbeat, 20.0 ms) and three trials of the last row stopped a healthy bus too. Cross-bus Estop skew in the all-axes rows: p50 0.00 to 0.11 ms, max 0.05 to 0.90 ms, with one 5.43 ms trial (24 / 4, lost estimates). The variant's runs under 8 extra busy loops had tails of 24 to 103 ms in single trials of the all-axes rows (12 / 4 lost heartbeat 24.3 ms, 24 / 4 lost estimates 102.6 ms) and the pre-change code had 21.7 ms there, so on this box under heavy contention the 20 ms goal is a typical-case result, not a guarantee; the rows above are the ambient-load measurement of the final code.

### Deterministic simulated time (`--sim-time`, `tests/deterministic.rs`)

Every wall-clock figure above moves with the load on the box. `--sim-time` (with `--seed S`) runs the same loop, `CanSensor`, `CanMotor`, codec, watchdog and detectors on virtual time, so a seed fixes every latency, skew and load figure. The loop takes its time from a `Clock` (`run_loop` is `run_loop_with` on the system clock, resolved at compile time: no simulation branch exists in the production path), and every frame carries the instant it arrived (`FrameBus::recv_stamped`): the kernel's `SO_TIMESTAMPNS` stamp read from the `recvmsg` control data for SocketCAN, the send time for the in-memory bus, the bus model's delivery time here. The sensor judges silence by those arrival times, not by when it read the frame, and takes `FrameBus::now` for the rest. `SimWorld` supplies the other side: a virtual clock, ODrive axes stepped by events (the same `Axis` state machine as the threaded drives, each with a seeded phase of its periods), and a bus model that charges every frame its exact bit time from `bus_load` (stuff bits, CRC, inter-frame space at 1 Mbit/s) and arbitrates pending frames by id (`with_host_fifo` sends the host's frames in queue order, as SocketCAN's default queue does; `with_worst_case_frames` charges every frame the analysis' stuffed worst case, which is how `tests/fifo_sim.rs` compares the two). Waiting for a release or a frame runs the world's events up to that moment; the loop's own work takes no virtual time.

The gate (`cargo test --test deterministic`, in CI): every fault class under 20 ms at 12 axes on 2 and 4 buses and 24 axes on 4 buses, 500 Hz, fast detection, 30 injection phases, under all-axes and bus isolation, with the policy's axes (and only those) stopped; no false trip in 8 healthy 3 s runs at 24 / 4 (4 seeds, both policies), measured bus load never above the computed worst case; the same seed giving identical figures and another seed different ones. Release build, 30 phases per row; "worst of 8" is the largest max over seeds 1 to 8. The gate also asserts every max is within its row's bound. The table did not change when 8 busy loops ran alongside it (checked byte for byte).

| Axes / buses | Policy | Fault | Simulated p50 / p99 / max, seed 1 | Worst of 8 seeds | Bound |
|---|---|---|---|---|---|
| 12 / 2 | all axes | axis error | 3.4 / 8.1 / 8.2 ms | 8.2 | 13.0 |
| 12 / 2 | all axes | lost estimates | 8.5 / 11.4 / 11.7 ms | 12.8 | 19.5 |
| 12 / 2 | all axes | lost heartbeat | 9.2 / 12.7 / 13.1 ms | 13.1 | 19.8 |
| 12 / 2 | bus | axis error | 3.7 / 8.8 / 8.8 ms | 8.8 | 13.0 |
| 12 / 2 | bus | lost estimates | 8.6 / 11.4 / 11.4 ms | 12.8 | 19.5 |
| 12 / 2 | bus | lost heartbeat | 9.2 / 12.9 / 13.1 ms | 13.1 | 19.8 |
| 12 / 4 | all axes | axis error | 3.3 / 8.0 / 8.1 ms | 8.1 | 10.6 |
| 12 / 4 | all axes | lost estimates | 8.4 / 11.2 / 11.4 ms | 12.6 | 17.1 |
| 12 / 4 | all axes | lost heartbeat | 9.1 / 12.6 / 12.8 ms | 12.8 | 17.4 |
| 12 / 4 | bus | axis error | 3.5 / 8.6 / 8.6 ms | 8.6 | 10.6 |
| 12 / 4 | bus | lost estimates | 8.3 / 11.2 / 11.2 ms | 12.6 | 17.1 |
| 12 / 4 | bus | lost heartbeat | 9.1 / 12.6 / 12.6 ms | 12.7 | 17.4 |
| 24 / 4 | all axes | axis error | 3.4 / 6.3 / 6.8 ms | 8.3 | 13.0 |
| 24 / 4 | all axes | lost estimates | 8.5 / 11.4 / 11.7 ms | 12.8 | 19.5 |
| 24 / 4 | all axes | lost heartbeat | 9.7 / 12.7 / 13.1 ms | 13.1 | 19.8 |
| 24 / 4 | bus | axis error | 3.8 / 6.9 / 6.9 ms | 8.8 | 13.0 |
| 24 / 4 | bus | lost estimates | 8.6 / 11.4 / 11.4 ms | 12.8 | 19.5 |
| 24 / 4 | bus | lost heartbeat | 9.8 / 12.9 / 13.1 ms | 13.1 | 19.8 |

The bound includes bus time: `BusBudget::stop_delay` charges the frame in flight plus every command and background frame all axes of the fullest bus could have pending, twice (once ahead of the last good frame, once ahead of the Estop frames), plus one empty frame per axis; that adds 5.0 ms at 6 axes per bus (12 / 2 and 24 / 4) and 2.6 ms at 3 (12 / 4). `Detection::FAST` tolerates 2.1 periods of estimate silence and 1.8 of heartbeat silence (both were 2.5), which brings the guaranteed lost-heartbeat bound under 20 ms:

| Axes / buses | Lost heartbeat bound, tolerance 2.5 | 1.8 | Lost estimates, 2.5 | 2.1 | Axis error |
|---|---|---|---|---|---|
| 12 / 2 | 24.0 ms | 19.8 | 21.5 | 19.5 | 13.0 |
| 12 / 4 | 21.6 ms | 17.4 | 19.1 | 17.1 | 10.6 |
| 24 / 4 | 24.0 ms | 19.8 | 21.5 | 19.5 | 13.0 |

1.9 gives 20.4 ms at 6 axes per bus, so 1.8 is the largest heartbeat tolerance that fits (the estimates' is 2.1; 2.2 gives exactly 20.0); the other two options do not: more axes per bus lowering the bound would need about one axis per bus, and 4 ms heartbeats would raise bus load from 58 % to about 65 % at 6 axes. Every row stopped the policy's axes in all 30 trials (all axes: the loop e-stopped 30 of 30; bus: 6, 3 or 6 axes of the faulted bus, the loop running, no axis of another bus stopped), every maximum is inside its bound with at least 2.0 ms to spare (axis error at 12 / 4), and the worst of 144 trial sets (18 rows, 8 seeds) is 13.1 ms, down from 17.5 ms: lost heartbeat is 3 to 4.5 ms faster and lost estimates about 2 to 3 ms, axis error is unchanged. **The cost:** a drive may now be silent for 1.8 periods instead of 2.5 before the host trips, 4.8 ms late for a heartbeat instead of 9 ms. Simulated healthy runs only trip at 1.0 periods and below (no trip at 1.05 on 24 / 4 over 6 seeds, none down to 1.2 on all three shapes over 12 seeds), because the model has no drive jitter; on the wall-clock rig with 8 busy loops on the 8 cores, 24 axes on 4 buses tripped in 2 of 15 healthy 3 s runs at 1.8 against 0 of 15 at 2.5 (0 of 15 each on a quiet box). Healthy runs: 0 trips in 8 seeds of 5 s at 24 / 4, and the measured bus load is 507.8 to 510.3 kbit/s per bus (50.8 to 51.0 %) against 582.0 computed.

Where the two disagree, and why:

- **Tails and false trips.** Wall-clock maxima reach the bound (20.0 ms at 12 / 2, lost heartbeat, bus isolation) and 3 of 30 trials stopped a healthy bus at 24 / 4; simulated time has neither, because nothing on the host stalls. Those wall-clock tails are the host, not the protocol. The wall-clock fleet tests also failed once during this work (a false `SensorError` and a loop e-stop in a 3-trial run, at load average 6 to 10) and passed on rerun; the simulated gate cannot.
- **Between-axis skew.** Simulated 0.10 to 0.60 ms against about 0.01 to 0.05 ms wall at p50: the model charges the Estop frames their time on the wire (a bus's 3 to 12 frames of about 50 us each, in id order), which the in-memory bus does not. The bound now carries that bus time, so no simulated maximum exceeds it. All stay under 20 ms; the tightest is lost heartbeat at 13.1 ms.
- **Between-bus skew.** 0.00 to 0.11 ms simulated (every bus is serialised alike); wall-clock maxima of 0.9 to 5.4 ms were drive threads waking late.
- **Medians.** Simulated lost-estimate p50 is 12.1 to 13.7 ms against 9.9 to 12.3 ms wall. I have not isolated this. Both keep the same ends of the range; the simulated drives have independent phases (the threaded ones emit all axes in one burst), so their range is narrower and centred higher.
- **Not modelled.** Host stalls, scheduler jitter, CAN error frames and retransmissions, drive firmware latency, and the loop's own compute time. These figures bound the protocol and the detectors on an ideal host, so the wall-clock tables remain the measure of a loaded one.

A defect found by the first simulated run, now fixed: after warm-up the sensor started with a backlog of about 50 ms of drive frames, drained at most 4 frames per axis per tick and stamped silence at read time, so three of the four buses (axes 0 to 17) were isolated as silent at the first cycle under bus isolation (18 axes, mask 0x3FFFF). A host that backs up frames for longer than a detection window and then resumes would have done the same. Frames now carry their arrival time and silence is judged by it. Per bus the sensor keeps a horizon, the newest arrival read so far, advanced to now once the bus is drained and never more than 100 ms behind (so a bus that has gone quiet still trips, and a bus whose backlog is unread is not judged ahead of what was read). Frames that arrived before the sensor existed cannot report a fault. `a_backlog_of_drive_frames_at_start_does_not_isolate_healthy_buses` (50 and 80 ms) failed before the change and passes; `a_dead_drive_behind_a_start_up_backlog_is_isolated_within_budget` keeps a genuinely dead drive inside its bound; the sim rig no longer primes the sensor. Not verified here: the kernel's arrival stamp on a real CAN_RAW socket (no vcan on this box; the socketpair test only checks the stamp is plausible).

### Drive timing noise and host load (`fleet-healthy`, `--fw-jitter`, `scripts/load_stress.sh`)

The simulated drives were exact until now (random phase only). `SimOdriveConfig::with_firmware_jitter` adds **assumed** firmware timing noise to every periodic frame: 1 ms of uniform jitter (the cyclic rates are set in whole milliseconds) and 0.5 % of frames a further 0 to 3 ms late. ODrive publishes no timing specification for its cyclic CAN messages, so neither figure is a measurement; they are fixed in one place and were not tuned to a result. `fleet-healthy --runs R` repeats a fault-free 3 s run and prints the share that tripped a detector (the loop e-stopped or an axis was isolated); on simulated time, run `i` uses seed `seed + i`. 24 axes on 4 buses, 40 runs per cell, all-axes policy, release build; `--late-ms` raises the late-frame bound to stress the setting:

| Tolerance (estimates / heartbeat) | No noise | 3 ms late (assumed) | 4 ms | 5 ms | 6 ms |
|---|---|---|---|---|---|
| 1.8 / 1.8 (previous FAST) | 0 % | 0 % | 15 % | 100 % | 100 % |
| **2.1 / 1.8 (FAST now)** | 0 % | 0 % | 0 % | 30 % | 100 % |
| 2.5 / 1.8 | 0 % | 0 % | 0 % | 30 % | 95 % |
| 2.5 / 2.5 (before the 20 ms bound) | 0 % | 0 % | 0 % | 0 % | 0 % |

Estimates trip first at equal tolerance (5 ms period against 6 ms: 4 ms of slack at 1.8 against 4.8), which is why they got the larger tolerance (a bound of 19.5 ms against 19.8). The heartbeat's 1.8 cannot grow at 6 axes per bus: 1.9 already gives a 20.4 ms bound. So FAST rides out frames up to about 4 ms later than the assumed noise, and not 5 ms; only the 2.5 / 2.5 tolerances survive 6 ms, and their bounds are 21.5 and 24.0 ms. `tests/deterministic.rs` pins the separation (16 runs with frames up to 4 ms late: the single 1.8 tolerance trips, FAST does not).

Host load, wall clock (`scripts/load_stress.sh`: 8 busy loops on 8 cores, healthy 3 s runs, 24 axes on 4 buses, no simulated noise, 50 runs per row from two batches; the box was shared, load average 5 to 10 with the loops running):

| Tolerance (estimates / heartbeat) | Healthy runs tripped |
|---|---|
| 2.5 / 2.5 | 1 of 50 (2 %) |
| 1.8 / 1.8 | 8 of 50 (16 %) |
| 2.1 / 1.8 (FAST now) | 7 of 50 (14 %) |

The split does **not** fix this: under busy loops the threaded simulated drives are descheduled for several milliseconds, the same as late frames of 5 ms and more, which no tolerance under the 20 ms bound can absorb. Those are the rig's drive threads, not a real drive (a real drive's timer does not wait for the host's scheduler), but the trade is plain: the detection bound is the silence timeout plus 2 loop ticks plus bus time, so a longer tolerance for host-side stalls costs guaranteed latency one for one. What would buy slack without breaking 20 ms: fewer axes per bus (at 3 axes the bound has 2.6 ms spare), or a faster loop (each 1 ms of tick is 2 ms of bound).

### Real-time rig and a 1 kHz loop (`--rt`, `--detect fast1k --loop-hz 1000`)

**Real-time flags for the fleet rig.** `--rt` now reaches the wall-clock fleet runs (`fleet-healthy`, `fleet-load`, `fleet-estop`), not only the soak: the loop thread gets SCHED_FIFO `--rt-prio` (80), `mlockall` and a pinned CPU (`--rt-cpu`, default the highest allowed), and the simulated drive thread, which stands in for hardware that never waits for the host, gets priority `--rt-prio + 10` on its own CPU (`--rt-drive-cpu`, default the second highest). `--rt-isolated` declares those CPUs reserved, so pinning is applied even when SCHED_FIFO is denied. Each step that is denied logs one JSON `rt_degraded` warning from its own thread and the run continues. In the library: `RigConfig::rt` for the loop, `SimOdriveConfig::rt` for the drives.

**What the development box allows, tried (the CI runner below has no such limits):** SCHED_FIFO is refused (`Operation not permitted`: RLIMIT_RTPRIO is 0, no CAP_SYS_NICE; `chrt -f 1 true` fails the same way), `mlockall` fails with `Cannot allocate memory` (RLIMIT_MEMLOCK), CPU pinning works. So "RT on" here means the fall-back path plus pinning; real SCHED_FIFO and memory locking are **not** tested and need the RT Linux machine.

**Real-time rig on a CI runner** (`.github/workflows/real-time.yml`, [run 49078597261](https://github.com/Whynotus777/quantum-robotics-control-loop/actions/runs/49078597261)). A GitHub-hosted `ubuntu-latest` VM (Ubuntu 26.04, kernel 7.0.0-1018-aws, 4 cores, Intel Xeon 6975P-C) has passwordless sudo, so the job loads `vcan`, creates `vcan0..vcan5`, runs the vcan tests and `scripts/run_vcan.sh`, raises RLIMIT_RTPRIO and RLIMIT_MEMLOCK with `prlimit`, and runs `scripts/real_time_report.sh`; the demo logged `SCHED_FIFO 80 granted; mlockall granted; pin to cpu 3 granted` with no `rt_degraded` warning. The vcan arrival-stamp test passed with `unstamped_frames() == 0`, so those arrivals carry the kernel's `SO_TIMESTAMPNS` stamp, not the read-time fallback. Healthy runs under 4 busy loops (one per core), 24 axes, 40 runs of 3 s per row:

**Which CPU the loop is pinned to (CI, 20 runs each, real-time granted).** Pinning the jogs to CPU 0 passed 20/20 with a worst wake of 791 us and no jog over 1 ms, so it did not reproduce the 6 to 7 ms stalls of the earlier 17/20. The last CPU (3) passed 20/20 twice, with worst wakes of 182 and 429 us. Unpinned passed 20/20 but reached 4,378 us, with 5 jogs over 1 ms. The 17/20 is therefore read as runner noise, and the default pin stays the last CPU.


| Setup | Healthy runs tripped |
|---|---|
| 500 Hz, FAST, 4 buses | 0 of 40 |
| 500 Hz, FAST, 4 buses, `--rt` | 0 of 40 |
| 1 kHz, FAST_1KHZ, 6 buses | 0 of 40 |
| 1 kHz, FAST_1KHZ, 6 buses, `--rt` | 0 of 40 |

Isolation latency under the same load (24 axes, all-axes policy, 20 trials per fault, p50 / p99 / max ms; every maximum is inside its bound):

| Setup | Axis error | Lost estimates | Lost heartbeat |
|---|---|---|---|
| 500 Hz, FAST | 3.8 / 7.6 / 7.6 (bound 13.0) | 8.7 / 12.7 / 12.7 (bound 19.5) | 10.4 / 12.8 / 12.8 (bound 19.8) |
| 500 Hz, FAST, `--rt` | 3.2 / 6.2 / 6.2 (bound 13.0) | 8.5 / 11.5 / 11.5 (bound 19.5) | 8.6 / 11.9 / 11.9 (bound 19.8) |
| 1 kHz, FAST_1KHZ | 4.6 / 7.4 / 7.4 (bound 10.4) | 13.3 / 15.5 / 15.5 (bound 19.9) | 12.0 / 16.4 / 16.4 (bound 19.8) |
| 1 kHz, FAST_1KHZ, `--rt` | 3.5 / 6.5 / 6.5 (bound 10.4) | 13.3 / 15.2 / 15.3 (bound 19.9) | 12.0 / 15.2 / 15.2 (bound 19.8) |

Read with care: the runner is one shared 4-core VM. An earlier run of the same job (20 runs per row, a different VM) tripped 1 of 20 at 1 kHz without `--rt` and 0 elsewhere, and the plain `cargo test` job on a shared runner once tripped a healthy 6-axis FAST run (the test now retries up to three times), so a rate of 0 to 5 % is inside the run-to-run spread and 40 runs cannot separate the four rows. What `--rt` buys here is a small, consistent cut in typical and tail latency (500 Hz lost estimates p99 12.7 to 11.5 ms, lost heartbeat 12.8 to 11.9 ms; 1 kHz axis error 7.4 to 6.5 ms), not a measurable change in false trips; at 1 kHz lost estimates and heartbeat are the same within noise. The busy loops are ordinary-priority tasks, so FIFO threads were barely contended, and this is not an isolated CPU.

**1 kHz loop.** Commands double, so a 1 Mbit/s bus carries at most 4 axes at 1 kHz (6 axes need 86.7 % against the 70 % limit; the config is refused, as is 12 on 2 buses), and 24 axes need 6 buses. Worst-case load per bus at 4 axes: 578 kbit/s (57.8 %), at 3: 433.5 kbit/s (43.4 %). The 1 ms tick takes 2 ms off every bound, which buys tolerance (`Detection::FAST_1KHZ`: 2.9 estimate and 2.4 heartbeat periods, valid for up to 4 axes per bus):

| Loop / axes per bus | Tolerance (estimates / heartbeat) | Bounds (estimates / heartbeat) | Silence tolerated beyond the period (estimates / heartbeat) | Largest tolerances under 20 ms |
|---|---|---|---|---|
| 500 Hz / 6 | 2.1 / 1.8 | 19.5 / 19.8 ms | 5.5 / 4.8 ms | 2.2 / 1.8 |
| 500 Hz / 4 | 2.1 / 1.8 | 17.9 / 18.2 ms | 5.5 / 4.8 ms | 2.5 / 2.1 |
| 500 Hz / 3 | 2.1 / 1.8 | 17.1 / 17.4 ms | 5.5 / 4.8 ms | 2.7 / 2.2 |
| **1 kHz / 4** | 2.9 / 2.4 | 19.9 / 19.8 ms | 9.5 / 8.4 ms | 2.9 / 2.4 |
| 1 kHz / 3 | 2.9 / 2.4 | 19.1 / 19.0 ms | 9.5 / 8.4 ms | 3.1 / 2.5 |

Simulated isolation latency at 1 kHz with FAST_1KHZ (release, 30 phases, seed 1 and worst of 8 seeds; the gate `twenty_four_axes_on_six_buses_at_1_khz_meet_the_bound` holds every row inside its bound):

| Axes / buses | Policy | Fault | Simulated p50 / p99 / max, seed 1 | Worst of 8 seeds | Bound |
|---|---|---|---|---|---|
| 12 / 3 | all axes | axis error | 4.1 / 6.3 / 6.5 ms | 6.8 | 10.4 |
| 12 / 3 | all axes | lost estimates | 12.0 / 14.9 / 15.0 ms | 15.5 | 19.9 |
| 12 / 3 | all axes | lost heartbeat | 12.3 / 15.1 / 15.2 ms | 15.5 | 19.8 |
| 12 / 3 | bus | axis error | 4.4 / 6.3 / 6.5 ms | 6.9 | 10.4 |
| 12 / 3 | bus | lost estimates | 12.0 / 14.9 / 15.0 ms | 15.4 | 19.9 |
| 12 / 3 | bus | lost heartbeat | 12.3 / 15.0 / 15.1 ms | 15.4 | 19.8 |
| 24 / 6 | all axes | axis error | 4.1 / 6.2 / 6.5 ms | 6.8 | 10.4 |
| 24 / 6 | all axes | lost estimates | 12.0 / 14.9 / 15.0 ms | 15.5 | 19.9 |
| 24 / 6 | all axes | lost heartbeat | 12.3 / 15.0 / 15.2 ms | 15.5 | 19.8 |
| 24 / 6 | bus | axis error | 4.4 / 6.3 / 6.5 ms | 6.9 | 10.4 |
| 24 / 6 | bus | lost estimates | 12.0 / 14.9 / 15.0 ms | 15.4 | 19.9 |
| 24 / 6 | bus | lost heartbeat | 12.3 / 15.0 / 15.1 ms | 15.4 | 19.8 |

Healthy false trips with the assumed drive noise (`--fw-jitter`, `--late-ms`), 24 axes, 40 simulated 3 s runs per cell:

| Setting | 3 ms late | 4 ms | 5 ms | 6 ms | 8 ms | 10 ms |
|---|---|---|---|---|---|---|
| 500 Hz, 4 buses (6 axes each), FAST 2.1 / 1.8 | 0 % | 0 % | 30 % | 100 % | 100 % | 100 % |
| 1 kHz, 6 buses, FAST 2.1 / 1.8 | 0 % | 0 % | 47.5 % | 100 % | 100 % | 100 % |
| **1 kHz, 6 buses, FAST_1KHZ 2.9 / 2.4** | 0 % | 0 % | 0 % | 0 % | 0 % | 100 % |

The 1 kHz gain is the tolerance, not the rate: the same 2.1 / 1.8 at 1 kHz is no better than at 500 Hz. FAST_1KHZ rides out frames up to about 8 ms late against about 4 ms.

Healthy wall-clock runs under 8 busy loops (`scripts/load_stress.sh`), 24 axes, 30 runs of 3 s per row, shared box (other jobs ran too; load average 6 to 13 with the loops):

| Setup | Healthy runs tripped |
|---|---|
| 500 Hz, FAST, 4 buses, busy loops on all 8 cores (earlier batch: 7 of 50, 14 %) | 9 of 30 (30 %) |
| same with `--rt` (SCHED_FIFO and mlockall denied, so only the fall-back) | 4 of 30 (13 %) |
| **1 kHz, FAST_1KHZ, 6 buses, busy loops on all 8 cores** | **0 of 30 (0 %)** |
| 500 Hz, FAST, busy loops confined to cpus 0-5 | 2 of 30 (7 %) |
| same, loop on cpu 7 and drives on cpu 6 (`--rt --rt-isolated`, no SCHED_FIFO) | 0 of 30 (0 %) |
| 1 kHz, FAST_1KHZ, busy loops on cpus 0-5, loop and drives pinned (`--rt --rt-isolated`) | 3 of 30 (10 %) |

Read with care: the two rows of the same effective setting (500 Hz FAST, all cores busy) differ, 30 % and 13 %, so run-to-run spread on this shared box is that large; the only clear signal is 1 kHz with the longer tolerances unpinned, 0 of 30. The pinned rows are inconclusive: other jobs on the box can still land on cpus 6 and 7, and the pinned 1 kHz row tripped 3 times where the unpinned one did not. The runner section above covers SCHED_FIFO, `mlockall` and vcan; still untested: a `PREEMPT_RT` kernel with an isolated CPU (`isolcpus`, `nohz_full`), and any real CAN interface, which need the RT Linux/CAN machine.

### Bus timing: wire time, arbitration and queuing (`can/queuing.rs`, `examples/bus_capacity.rs`)

The bus model has three layers. **Wire time:** classic frames are charged their exact stuffed length (CRC-15 and the stuff bits that frame needs); CAN FD frames with bit-rate switch (1 Mbit/s arbitration, 5 Mbit/s data) are charged the stuffed worst case, since the exact CRC-17/21 and fixed stuff bits are not modelled (`BusBudget::wire_bits`; the simulated bus, `--sim-time` with `--fd-data-bitrate`, now times FD this way). **Arbitration:** the simulated bus already picks the lowest id among the frames pending each time the bus goes idle, and never preempts a frame on the wire. **Queuing:** `BusBudget::responses` is the worst-case response-time analysis for exactly that bus (Davis, Burns, Bril and Lukkien, 2007: critical instant, blocking by one lower-priority frame, several releases per busy period), and `Detection::check_queuing` rejects a config whose healthy frames can be later than the detector tolerates. A test releases every stream at once on an idle bus and holds the analysis to within one blocking frame above the simulation.

Most axes per bus, each column adding a limit to the one before it (load is the existing 70 % rule; queuing deadlines mean no frame ever waits longer than its own period; the tolerance column is `check_queuing`; the last is the 20 ms bound with the bus time of `stop_delay`), and the worst response at the last axis count:

| Loop | Bus | Detection | 70 % load | + queuing deadlines | + detector tolerance | + 20 ms bound | Worst command / estimates / heartbeat response at the last |
|---|---|---|---|---|---|---|---|
| 500 Hz | classic 1 Mbit/s | FAST | 7 | 5 | 5 | 5 | 1.82 / 1.73 / 1.82 ms at 5 axes |
| 500 Hz | FD 1 / 5 Mbit/s | FAST | 15 | 12 | 12 | 12 | 1.94 / 1.89 / 1.94 ms at 12 axes |
| 1000 Hz | classic 1 Mbit/s | FAST_1KHZ | 4 | 2 | 2 | 2 | 0.73 / 0.64 / 0.73 ms at 2 axes |
| 1000 Hz | FD 1 / 5 Mbit/s | FAST_1KHZ | 10 | 6 | 6 | 6 | 0.97 / 0.92 / 0.97 ms at 6 axes |
| 1000 Hz | classic 1 Mbit/s | FAST | 4 | 2 | 2 | 2 | 0.73 / 0.64 / 0.73 ms at 2 axes |
| 1000 Hz | FD 1 / 5 Mbit/s | FAST | 10 | 6 | 6 | 6 | 0.97 / 0.92 / 0.97 ms at 6 axes |

Worst command response in ms against the loop period (the lowest-priority axis's command, every stream released together):

| Loop (period) | Bus | 2 axes | 3 axes | 4 axes | 5 axes | 6 axes | 8 axes | 10 axes | 12 axes |
|---|---|---|---|---|---|---|---|---|---|
| 500 Hz (2 ms) | classic | 0.73 | 1.09 | 1.46 | 1.82 | 2.67 | 3.58 | 9.77 | overload |
| 500 Hz (2 ms) | FD 1 / 5 | 0.32 | 0.49 | 0.65 | 0.81 | 0.97 | 1.29 | 1.62 | 1.94 |
| 1000 Hz (1 ms) | classic | 0.73 | 1.28 | 1.75 | 2.58 | 3.62 | overload | overload | overload |
| 1000 Hz (1 ms) | FD 1 / 5 | 0.32 | 0.49 | 0.65 | 0.81 | 0.97 | 1.63 | 2.49 | 3.01 |

What this says:

- **Load, bound and tolerance are not what limits classic CAN at 1 kHz; the command deadline is.** The 70 % rule allows 4 axes per classic bus at 1 kHz (and 24 axes need 6 buses, which still holds on load and on the 20 ms bounds: 24 axes on 6 buses gave a simulated worst lost heartbeat of 15.2 ms against a bound of 19.8 ms). But if every axis's frames can arrive together, the lowest-priority axis's command waits 1.75 ms at 4 axes, longer than the 1 ms period, and only 2 axes per bus keep every frame inside its period. The same is true at 500 Hz classic: 7 axes pass 70 %, 6 pass the 19.8 ms bound, **5** keep every command inside 2 ms (6 axes: 2.67 ms).
- **What a late command costs.** It is not unsafe and the detectors are not affected (the estimates and heartbeat lateness stays far inside the tolerance in every row, so the tolerance column equals the deadline column), but the last axes of a full bus run on a command one or more ticks old, and at 4 axes and 1 kHz that is up to 1.75 ticks. Choose by which you need: the load and bound columns say a bus is safe; the deadline column says it is also prompt.
- **The 6-bus claim.** Holds for load and for guaranteed detection (24 axes need 6 classic buses at 1 kHz; 5 are refused with "6 buses would carry them", under test). With a one-tick command deadline it needs 12 classic buses, or 4 with CAN FD (6 axes per FD bus), and 3 FD buses carry them on load and bound alone (10 per bus). With FD 1 / 5 Mbit/s at 1 kHz, 24 axes on 3 buses gave a simulated worst lost heartbeat of 15.3 ms against a bound of 19.4 ms.
- **Not modelled:** drift between drives' clocks beyond the critical instant, error frames and retransmission, and the exact FD CRC and stuff bits. The analysis assumes ODrive-like ids with an axis's own streams ranked estimates, heartbeat, command rather than by command id.

**Preset `fd-24x3`** (`RigConfig::<24>::fd_24x3()`, `--preset fd-24x3 --axes 24`): 24 axes at 1 kHz on 3 CAN FD buses (1 / 5 Mbit/s), 8 axes each, FAST_1KHZ. The test `the_fd_24x3_preset_fits_its_buses_passes_check_queuing_and_meets_the_bound` checks the load, `check_queuing` and the 20 ms bound.

**Host transmit order** (`TxOrder`, `BusBudget::responses_with`). By default the analysis assumes the controller offers its lowest-id frame. `TxOrder::HostFifo` models SocketCAN's default queue instead: the loop enqueues one command per axis in axis order each cycle, and a command waits behind every command enqueued before it, whatever its id. The host queue is analysed as one FIFO stream of one command per axis per cycle; every drive frame may delay the frame at its head. Drive frames are sent by their own controllers and keep their id-order responses. Worst command response at 1 kHz FAST_1KHZ (`cargo run --release --example bus_capacity`):

| 1 kHz FAST_1KHZ config | Axes per bus | Command by id | Command, host FIFO | Drive estimates / heartbeat (FIFO does not change them) |
|---|---|---|---|---|
| classic 1 Mbit/s, 6 buses | 4 | 1.75 ms | 1.59 ms (-0.15) | 1.65 / 1.75 ms |
| FD 1 / 5 Mbit/s, 3 buses (fd-24x3) | 8 | 1.63 ms | 1.35 ms (-0.28) | 1.59 / 1.63 ms |
| FD 1 / 5 Mbit/s, 6 axes per bus | 6 | 0.97 ms | 1.03 ms (+0.06) | 0.92 / 0.97 ms |

The FIFO queue does not raise the worst command response on the two full configs: the loop enqueues in axis order, which is priority order, so the queue head is the highest-priority command still waiting, and it wins arbitration against drive frames that would beat a low-priority command waiting on its own. It costs a little where the bus is lightly loaded (6 FD axes: +0.06 ms). The FIFO figures are analysis only; no simulation of a FIFO transmit queue exists yet to check them against, and they assume the host enqueues in axis order.

**Startup on real CAN.** `CanSensor::wait_for_feedback` reads until every axis has reported once (at most 2 s), then restarts the silence clocks and keeps that sample for the loop's first reads (a read waits only a quarter period, 500 us, while the simulated drive streams every 1 ms, so dropping it would fail the first read again); if nothing arrives it fails with `no feedback at startup` instead of the loop tripping `SensorError` at cycle 0. The `--can` demo calls it before the loop, and `scripts/run_vcan.sh` no longer sleeps before starting the demo.

### Step response (`examples/step_response.rs`)

```
position (top = 1.02), time 0..2.0 s, '-' = target:
  |       -------**************************************************
  |             **                                                 
  |            **                                                  
  |           **                                                   
  |          **                                                    
  |          *                                                     
  |         **                                                     
  |         *                                                      
  |        **                                                      
  |        *                                                       
  |       **                                                       
  |********                                                        
  +----------------------------------------------------------------

Response metrics (from 1000 recorded samples):
  rise time 10-90%   : 172 ms
  peak overshoot     : 1.54 %
  settling time (2%) : 264 ms
  final value        : 1.0000  (steady-state error 0.0000)

Loop timing and safety (this machine, normal scheduler):
cycles            : 1000
wake jitter  (us) : min 0.0  p50 0.1  p99 5950.9  p99.9 7960.4  max 7961.7
cycle exec   (us) : p50 0.4  p99 1.4  max 8.1
overruns          : 77   late starts (>= 1 period): 76
achieved rate     : 500.01 Hz   deadline misses: 77   clamped cycles: 3
safety state      : Running
```

### Soak (`examples/jitter_soak.rs`)

```
jitter soak: 500 Hz for 30 s, spin tail 100 us
cycles            : 15000
wake jitter  (us) : min 0.0  p50 0.1  p99 3973.9  p99.9 5922.7  max 9917.7
cycle exec   (us) : p50 0.4  p99 1.7  max 498.9
overruns          : 2021   late starts (>= 1 period): 2021
achieved rate     : 500.002 Hz   deadline misses: 2021   safety: Running

wake-up jitter histogram (15000 cycles):
  <= 1 us          10011   66.740 %
  <= 10 us            65    0.433 %
  <= 100 us          172    1.147 %
  <= 1 ms            665    4.433 %
  <= 1 period       2066   13.773 %
  > 1 period        2021   13.473 %

worst 5 cycles (time into run, jitter):
  t =    0.002 s     10031.9 us
  t =   12.770 s      9917.7 us
  t =    2.618 s      9906.1 us
  t =    0.004 s      8035.8 us
  t =   12.772 s      7919.9 us
```

### Demo (`control_loop_demo`)

```
# $ cargo run --release --bin control_loop_demo -- --seconds 3          (500 Hz)
# $ cargo run --release --bin control_loop_demo -- --seconds 3 --hz 1000
quantum-control-core demo: 500 Hz for 3 s, 3 joints, spin tail 100 us
elapsed           : 2.998 s   achieved rate: 500.33 Hz (period 2000 us)
cycles            : 1500
wake jitter  (us) : min 0.0  p50 0.2  p99 3858.7  p99.9 5424.0  max 5426.9
cycle exec   (us) : p50 0.3  p99 1.3  max 5.0
overruns          : 315   late starts (>= 1 period): 315
deadline misses   : 315   clamped cycles: 3
safety            : Running
final position    : [1.0, -0.5, 0.25]
last command      : [0.0, -0.0, 0.0]
quantum-control-core demo: 1000 Hz for 3 s, 3 joints, spin tail 100 us
elapsed           : 3.001 s   achieved rate: 999.68 Hz (period 1000 us)
cycles            : 3000
wake jitter  (us) : min 0.0  p50 959.4  p99 4962.9  p99.9 5973.2  max 6987.1
cycle exec   (us) : p50 0.2  p99 1.0  max 1.1
overruns          : 1268   late starts (>= 1 period): 1268
deadline misses   : 1268   clamped cycles: 0
safety            : Estopped (DeadlineMisses at cycle 7)
final position    : [0.0, 0.0, 0.0]
last command      : [0.0, 0.0, 0.0]
```

On a loaded host the watchdog does its job: when wake-ups are late enough, consecutive deadline misses e-stop the loop (`Estopped (DeadlineMisses ...)`). For real use run in real-time mode (`--rt`, [RT.md](RT.md)) on a PREEMPT_RT kernel with isolated CPUs, then measure again.

### Benchmarks (`cargo bench`, computation only)

```
hot-path micro-benchmarks (3 joints unless noted)

PdController::step                         median      1.5 ns/iter   (min 1.4, max 1.5)
Watchdog::filter (alternating clamp)       median      9.9 ns/iter   (min 9.9, max 10.4)
Watchdog::check_sensor + record_cycle      median      1.3 ns/iter   (min 1.2, max 1.5)
LoopStats::record (pre-sized Vecs)         median     10.8 ns/iter   (min 9.5, max 11.4)
one full cycle: read+PD+filter+write (sim) median    162.1 ns/iter   (min 158.2, max 181.2)
```

This block is from a quieter moment on the shared VM. The same benchmarks run again at a load average of about 100 on 8 vCPUs came out roughly 10x slower (for example one full simulated cycle at 1937 ns instead of 162 ns), so treat all timings here as contention-dependent. For scale, even the loaded figure is about 0.1% of a 2 ms period.

## Run on RTX 5090

This loop is CPU real-time and uses no GPU. The GPU side (model training and inference) lives in qortex; the `qortex-rs` student policy plugs in through the `Controller` trait above.

On the 5090 host (only Rust is needed here):

```bash
git clone https://github.com/Whynotus777/quantum-robotics-control-loop && cd quantum-robotics-control-loop
scripts/run_5090.sh          # env: JOBS=<cargo jobs> SOAK_SECS=<soak seconds, default 10> OUT=<capture dir, default target/run_5090>
```

It builds release, runs fmt, clippy, all tests, the demos, the soak and the benchmarks, then prints the test totals and soak result; test logs go to `target/run_5090/`; captures and `loop_reports.jsonl` go to `$OUT`. For meaningful jitter numbers, run it on an otherwise idle machine.

## Status and next steps

Skeleton and simulation, a SocketCAN driver and an ODrive codec that have not met a real drive (they are exercised against a simulated one). Not done: EtherCAT and serial drivers, transport to the layers above (e.g. Zenoh or shared memory), PREEMPT_RT tuning and `cyclictest` validation, and removing the `Mutex` from the sim path.

## License

Proprietary (`LicenseRef-Proprietary` in `Cargo.toml`). All rights reserved.
