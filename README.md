# quantum-robotics-control-loop

Skeleton of a fixed-rate control loop for robots, written in Rust. It is the
first piece of **Quantum Robotics' universal robotics OS**.

The loop reads a sensor, runs a PD controller, passes the command through a
safety watchdog, and writes a motor command at a fixed, configurable rate.
All I/O in this repo is **simulated**: a damped-mass plant per joint, plus a
simulated encoder/velocity sensor. No hardware has been touched.

## What the loop does

Each cycle `k` is released at the absolute deadline `start + k * period`
(`period = 1 / hz`), so sleep error does not accumulate. The thread sleeps
until `deadline - spin_tail`, then busy-waits the remaining tail (default
100 µs) for tighter wake-ups.

1. **Sense**: `SensorInput::read()` returns a `Sample<N>` with joint values,
   velocities, capture time and a sequence number.
2. **Control**: `Controller::step(measured, velocity, target, dt)`. The default
   is a per-joint PD law, `u = kp * (target - x) - kd * v`.
3. **Safety**: a `Watchdog` checks sensor freshness, rejects NaN/inf commands,
   clamps command magnitude and per-cycle change, and tracks deadline misses.
4. **Actuate**: `MotorOutput::write(command)`, or `MotorOutput::emergency_stop()`
   if the watchdog has tripped.
5. **Stats**: wake-up jitter and cycle execution time are recorded per cycle.

**Rate.** The default is **500 Hz** (`LoopConfig::default()` and the demo's
`--hz` default). The rate is configurable: set `LoopConfig.hz` in code or pass
`--hz` to the demo, e.g. `--hz 1000`. The code does not enforce a min or max
rate.

Hardware is abstracted behind the `SensorInput<N>` and `MotorOutput<N>` traits,
so real drivers (CAN, EtherCAT, serial, ...) can replace the simulated ones
without changing the loop.

## Design rationale: ownership and no garbage collector

- **No garbage collector.** Rust has no runtime GC, so there are no GC pauses
  that could delay a cycle.
- **Fixed-size data per cycle.** Sensor samples, controller state and commands
  are fixed-size arrays (`[f64; N]`), and `IoError` carries a `&'static str`,
  so the sense → control → safety → actuate path itself does not allocate.
  One caveat: the timing stats append each cycle's jitter and execution time to
  `Vec`s that are pre-sized with `Vec::with_capacity` for the planned number of
  cycles, so they allocate up front rather than on the hot path in normal use.
- **Compile-time ownership of the I/O handles.** `run_loop` takes the sensor,
  motor, controller, watchdog and setpoint source as exclusive `&mut`
  references, generic over the traits. The compiler checks that the loop has
  unique access to them for the duration of the run, and dispatch is static.
- **Dedicated thread, not an async runtime.** The loop runs synchronously on a
  normal OS thread with absolute-deadline sleeps. tokio is used only for an
  optional, non-real-time telemetry side task: the loop does a non-blocking
  `try_send` into a bounded channel and drops samples if the collector falls
  behind, so telemetry cannot stall the loop.
- **Simulation caveat.** The simulated sensor and motor share the plant through
  an `Arc<Mutex<...>>`. A real driver would talk to hardware instead.

## Emergency stop (as implemented)

The watchdog latches an e-stop. Once latched, it stays latched until
`Watchdog::reset()` is called. It trips on any of these:

| Trigger | Condition (defaults) |
|---|---|
| Stale / frozen sensor (`StaleSensor`) | The time since the last *fresh* sample exceeds `sensor_timeout` (default **10 ms**). A sample counts as fresh only when its sequence number changes, so a frozen sensor that keeps returning the same sequence number goes stale. |
| Sensor read error (`SensorError`) | `SensorInput::read()` returns `Err`. |
| Motor write error (`MotorError`) | `MotorOutput::write()` returns `Err`. |
| Deadline misses (`DeadlineMisses`) | More than `max_consecutive_overruns` consecutive cycles (default **5**, so the 6th in a row) finish after the next cycle's release time. |
| Non-finite command (`NonFiniteCommand`) | The command contains NaN or infinity. |
| External (`External`) | `Watchdog::trip(EstopReason::External)` called from outside. |

What happens on an e-stop:

- The command is set to **zero on every channel**.
- The loop calls `MotorOutput::emergency_stop()` **once**. The simulated motor
  marks itself estopped and sets its command to zero, so the plant coasts under
  damping. The trait documents this as "zero torque / brakes".
- With the default `run_after_estop: true`, the loop keeps cycling until its
  duration ends, and the output stays safe. With `run_after_estop: false`, it
  exits at the e-stop.
- In normal operation the watchdog also clamps commands to `±max_command`
  (default 5.0) and limits the change per cycle to `max_delta_per_cycle`
  (default 1.0).

The demo can simulate a frozen sensor:
`cargo run --release --bin control_loop_demo -- --freeze-sensor-at 1.5`

## Timing and overruns

The loop records an **overrun** when a cycle's wake-up jitter plus its
execution time exceeds one period, meaning the cycle finished after the next
cycle was due. It records a **late start** when a cycle starts at least one
full period late. The demo prints both counts, along with jitter and execution
time percentiles (the first 50 cycles are skipped as warm-up).

These are measurements from whatever machine runs the demo. The code was
developed on a shared VM with a normal (non-real-time) kernel and default
scheduling. This repo contains no benchmark or test that guarantees zero
overruns or hard real-time behavior, and a run can show overruns under load.
For real-time use, run on a PREEMPT_RT kernel with `SCHED_FIFO`, isolated CPUs
and locked memory, then measure again.

## Build, test, run

Requires a stable Rust toolchain (built and tested with 1.85).

```bash
cargo build --release
cargo test            # 11 tests
cargo test --release

# Demo: 3 simulated joints, step target, default 500 Hz for 5 s
cargo run --release --bin control_loop_demo
cargo run --release --bin control_loop_demo -- --seconds 5 --telemetry
cargo run --release --bin control_loop_demo -- --hz 1000 --seconds 5
cargo run --release --bin control_loop_demo -- --freeze-sensor-at 1.5   # stale-sensor e-stop
cargo run --release --bin control_loop_demo -- --spin-us 0              # pure sleep, no spin tail
cargo run --release --bin control_loop_demo -- --rt                     # try SCHED_FIFO (needs rtprio permission)
```

The tests cover the PD law, magnitude and slew clamping, the NaN, stale-sensor
and consecutive-deadline-miss trips, e-stop latching and reset, stats
percentiles, the simulated sensor/motor round trip, convergence to the setpoint
at 500 Hz, and e-stop on a frozen sensor and on a sensor read error.

## Layout

```
├── Cargo.toml
├── run_output.txt          # captured demo output from the development machine
├── test_output.txt         # captured cargo test summary
├── src/
│   ├── lib.rs              # module overview + layer diagram
│   ├── traits.rs           # SensorInput, MotorOutput, Sample<N>, IoError
│   ├── controller.rs       # Controller trait, PdController
│   ├── safety.rs           # Watchdog: clamp, slew limit, e-stop triggers
│   ├── sim.rs              # SimMotor (damped plant), SimSensor, SharedMotor
│   ├── loop_rt.rs          # fixed-rate loop, absolute-deadline sleep + spin tail, StopFlag
│   ├── stats.rs            # jitter / exec-time percentiles, overruns, late starts
│   ├── telemetry.rs        # optional tokio side task (non-real-time)
│   └── bin/control_loop_demo.rs
└── tests/control_loop.rs   # 11 tests
```

## Status

Skeleton / simulation only. Real hardware drivers, transport to higher layers,
and real-time OS tuning are future work.

## License

Proprietary (`LicenseRef-Proprietary` in `Cargo.toml`). All rights reserved.
