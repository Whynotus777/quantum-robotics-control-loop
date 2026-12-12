# quantum-robotics-control-loop

[![CI](https://github.com/Whynotus777/quantum-robotics-control-loop/actions/workflows/ci.yml/badge.svg)](https://github.com/Whynotus777/quantum-robotics-control-loop/actions/workflows/ci.yml)

A fixed-rate **sense → control → safety → actuate** loop in Rust, behind hardware traits, with a
safety watchdog that latches an e-stop. It is the first piece of Quantum Robotics' universal
robotics OS. All I/O in this repo is **simulated**; no hardware has been touched.

## Quickstart

```bash
cargo test --all-targets -- --test-threads=1      # 52 tests (serial: some measure wall-clock timing)
cargo run --release --bin control_loop_demo        # 3-joint demo, 500 Hz
cargo run --release --example step_response        # closed-loop step response + metrics
cargo run --release --example jitter_soak -- --seconds 60
cargo bench                                        # per-cycle micro-benchmarks
scripts/run_5090.sh                                # everything above, with a summary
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
| `sim` | Damped-mass joints, simulated sensor, fault and disturbance injection. |
| `telemetry` | Optional tokio consumer fed by `try_send`; samples are dropped, never awaited. |

- **No garbage collector**, so no GC pauses. Per-cycle data are `[f64; N]`; the only growth is the stats `Vec`s, which are pre-sized for the planned cycle count.
- **Compile-time ownership.** `run_loop` takes the sensor, motor, controller and watchdog as exclusive `&mut` borrows with static dispatch.
- **A dedicated thread, not an async runtime**, for predictable wake-ups; tokio is used only for the non-real-time telemetry side task.
- The simulated sensor and motor share the plant through an `Arc<Mutex<..>>`; a real driver would not.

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
| `DeadlineMisses` | More than `max_consecutive_overruns` (**5**) cycles in a row finished after the next release. |
| `NonFiniteCommand` | The controller produced NaN or infinity. |
| `External` | `Watchdog::trip(EstopReason::External)`. |

On an e-stop the command is zeroed on every channel and `MotorOutput::emergency_stop()` is called **once**; no further writes are made. With `run_after_estop: true` (default) the loop keeps cycling to the end of its duration; with `false` it exits at the e-stop. In normal operation commands are clamped to `±max_command` (5.0) and `max_delta_per_cycle` (1.0).

## Verification

52 tests, all passing locally and in CI:

| Suite | Tests | What it checks |
|---|---|---|
| `tests/control_loop.rs` | 8 | Worked examples and end-to-end runs on the simulated plant: PD law, clamping, e-stop latching, stats percentiles, convergence at 500 Hz, e-stop on a frozen or failing sensor. |
| `tests/mock_loop.rs` | 17 | Scripted I/O with exact assertions: e-stop exactly once, writes stop afterwards, error paths, a controller slower than the period tripping the deadline-miss e-stop, NaN/inf never written, stop flag, full telemetry channel never stalls the loop, sensor stall and acquisition latency shorter vs longer than the timeout, and a property test over the freeze point. |
| `tests/properties.rs` | 12 | `proptest` properties: limits always hold, latching, stale threshold, deadline-miss reference model, reset, PD formula, stats ordering. |
| `tests/boundaries.rs` | 4 | Exact `>` vs `>=` boundaries. A manual mutation check on a scratch copy showed two comparison flips going undetected; these tests kill them. |
| `tests/scenarios.rs` | 10 | 6-joint arm with disturbance and fault injection (below). |
| doctest | 1 | The quickstart in the crate docs. |

**Arm scenarios** (plant J = 0.02, b = 0.05, PD kp = 4, kd = 0.4 at 500 Hz: simulation assumptions). Expectations are analytic, not tuned:

- Constant disturbance `d` leaves the steady-state offset `x = target + d/kp`.
- A sinusoidal reference is tracked within the linear-model error bound `A·|1 − H(jω)|` (measured worst error 0.067 rad against an allowed 0.111 rad in one run).
- A push mid-run is absorbed; a disturbance beyond the 5.0 command limit saturates without a fault.
- A frozen sensor or a motor write fault stops the whole arm; after `Watchdog::reset()` and a driver reset the arm converges again.
- A coarse encoder (0.01 rad quantisation) costs at most its resolution.
- A custom stateful PID controller, supplied through the `Controller` trait, removes the disturbance offset that PD alone leaves.

The loop tests use a config that never e-stops on late cycles, so they stay valid on a busy host; the deadline-miss e-stop has its own tests.

## Results

Measured on a shared 8-vCPU cloud VM (Intel Xeon, Linux 6.12, normal scheduler, rustc 1.85.1) that other jobs were using heavily, so wake-up jitter here reflects contention, not the loop. Re-run on your hardware; no real-time guarantee is claimed.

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
  peak overshoot     : 1.55 %
  settling time (2%) : 264 ms
  final value        : 1.0000  (steady-state error 0.0000)

Loop timing and safety (this machine, normal scheduler):
cycles            : 1000
wake jitter  (us) : min 0.0  p50 0.1  p99 0.4  p99.9 2609.7  max 3106.2
cycle exec   (us) : p50 0.5  p99 2.1  max 11.0
overruns          : 2   late starts (>= 1 period): 2
achieved rate     : 500.50 Hz   deadline misses: 2   clamped cycles: 3
safety state      : Running
```

### Soak (`examples/jitter_soak.rs`)

```
jitter soak: 500 Hz for 20 s, spin tail 100 us
cycles            : 10000
wake jitter  (us) : min 0.0  p50 844.4  p99 3984.9  p99.9 5311.0  max 7296.7
cycle exec   (us) : p50 0.4  p99 1.9  max 375.0
overruns          : 2546   late starts (>= 1 period): 2546
achieved rate     : 500.050 Hz   deadline misses: 2546   safety: Running

wake-up jitter histogram (10000 cycles):
  <= 1 us           4579   45.790 %
  <= 10 us            18    0.180 %
  <= 100 us           72    0.720 %
  <= 1 ms            427    4.270 %
  <= 1 period       2358   23.580 %
  > 1 period        2546   25.460 %

worst 5 cycles (time into run, jitter):
  t =    5.912 s      7296.7 us
  t =   17.706 s      6190.6 us
  t =   18.840 s      6132.2 us
  t =   19.150 s      5512.7 us
  t =   10.922 s      5322.5 us
```

### Demo (`control_loop_demo`)

```
$ cargo run --release --bin control_loop_demo
quantum-control-core demo: 500 Hz for 3 s, 3 joints, spin tail 100 us
elapsed           : 2.998 s   achieved rate: 500.33 Hz (period 2000 us)
cycles            : 1500
wake jitter  (us) : min 0.0  p50 0.1  p99 1261.5  p99.9 3929.7  max 4018.6
cycle exec   (us) : p50 0.4  p99 1.7  max 3.4
overruns          : 8   late starts (>= 1 period): 8
deadline misses   : 8   clamped cycles: 3
safety            : Running
final position    : [1.0, -0.5, 0.25]
last command      : [0.0, -0.0, 0.0]
```

On a loaded host the watchdog does its job: when wake-ups are late enough, consecutive deadline misses e-stop the loop (`Estopped (DeadlineMisses ...)`). For real use run on a PREEMPT_RT kernel with `SCHED_FIFO` (`--rt`, needs rtprio), isolated CPUs and locked memory, then measure again.

### Benchmarks (`cargo bench`, computation only)

```
hot-path micro-benchmarks (3 joints unless noted)

PdController::step                         median      1.5 ns/iter   (min 1.4, max 1.5)
Watchdog::filter (alternating clamp)       median      9.9 ns/iter   (min 9.9, max 10.4)
Watchdog::check_sensor + record_cycle      median      1.3 ns/iter   (min 1.2, max 1.5)
LoopStats::record (pre-sized Vecs)         median     10.8 ns/iter   (min 9.5, max 11.4)
one full cycle: read+PD+filter+write (sim) median    162.1 ns/iter   (min 158.2, max 181.2)
```

## Run on RTX 5090

This loop is CPU real-time and uses no GPU. The GPU side (model training and inference) lives in qortex; the `qortex-rs` student policy plugs in through the `Controller` trait above.

On the 5090 host (only Rust is needed here):

```bash
git clone https://github.com/Whynotus777/quantum-robotics-control-loop && cd quantum-robotics-control-loop
scripts/run_5090.sh          # env: JOBS=<cargo jobs> SOAK_SECS=<soak seconds, default 10>
```

It builds release, runs fmt, clippy, all tests, the demos, the soak and the benchmarks, then prints the test totals and soak result; logs go to `target/run_5090/`. For meaningful jitter numbers, run it on an otherwise idle machine.

## Status and next steps

Skeleton and simulation only. Not done: hardware drivers (CAN, EtherCAT, serial), transport to the layers above (e.g. Zenoh or shared memory), PREEMPT_RT tuning and `cyclictest` validation, and removing the `Mutex` from the sim path.

## License

Proprietary (`LicenseRef-Proprietary` in `Cargo.toml`). All rights reserved.
