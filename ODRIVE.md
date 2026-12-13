# ODrive bring-up checklist (CANSimple, three axes)

Goal: the first real-motor test of `control_loop_demo --can can0 --odrive 0,1,2` with nothing left to look up. The codec follows the ODrive 0.6.x CAN protocol page (docs.odriverobotics.com, "CAN Protocol" and "CAN Bus Guide", firmware 0.6.12); firmware 0.6.11 or newer is recommended. ODrive v3.6 / 0.5.x boards use older error enums and have not been tried.

Joint `j` of the loop is the ODrive with node id `nodes[j]`. This checklist uses joints 0, 1, 2 = node ids 0, 1, 2.

| Node | Heartbeat | Encoder estimates | Estop | Set_Axis_State | Set_Controller_Mode | Clear_Errors |
|---|---|---|---|---|---|---|
| 0 | `001` | `009` | `002` | `007` | `00B` | `018` |
| 1 | `021` | `029` | `022` | `027` | `02B` | `038` |
| 2 | `041` | `049` | `042` | `047` | `04B` | `058` |

(Frame id = `node_id << 5 | cmd_id`.)

## 0. Safety setup (before power)

- [ ] Motors unloaded and free to turn, or the mechanism blocked in a safe pose; frame bolted down.
- [ ] A power switch or e-stop that cuts DC bus power is within reach, and a bench supply is current-limited.
- [ ] Every axis already spins correctly over USB with `odrivetool` (motor and encoder calibrated, closed loop works). The loop does not calibrate.
- [ ] Nobody touches the shaft; the first runs use a low torque cap (step 7).

## 1. Wiring and termination

- [ ] CANH to CANH, CANL to CANL on every node. One linear bus (daisy chain), stubs as short as possible, bus well under 25 m at 1 Mbit/s.
- [ ] **120 Ω at both physical ends and nowhere else.** The last ODrive: set its DIP switch to "CAN 120R". The host adapter end: 120 Ω in the adapter or an external resistor. Middle nodes: switch off.
- [ ] With everything unpowered, CANH to CANL reads about **60 Ω**. 120 Ω means one terminator is missing; 40 Ω means three.
- [ ] CAN GND wired between nodes and tied to DC- at one star point (see the ODrive CAN guide for your board; the S1 and Micro CAN GND is not tied to DC- internally).
- [ ] Host adapter: ODrive USB-CAN, PCAN-USB FD or a CAN hat; Linux SocketCAN driver loaded (`ip link` lists `can0`).

## 2. Node ids and CAN settings (once per axis, over USB)

```python
odrv0.axis0.config.can.node_id = 0                 # 1 and 2 on the other axes; each must be unique and below 0x3f
odrv0.axis0.config.can.heartbeat_msg_rate_ms = 100 # fault detection latency; 20 to 100 is sensible
odrv0.axis0.config.can.encoder_msg_rate_ms = 2     # must be <= the loop period (2 ms at 500 Hz); the default 10 ms starves the loop
odrv0.can.config.baud_rate = 1000000               # set it explicitly; 0 means autodetect and a 0.6.11+ axis stays silent while scanning
odrv0.save_configuration()
```

- [ ] Node id 0x3f is "unaddressed" and sends nothing. For a bus-only setup, `can_enumerate.py --channel can0 left=0 ... --save-config` from the ODrive repo assigns ids.
- [ ] Names move between firmware versions: confirm each with tab completion in `odrivetool`.

## 3. Axis-side safety (once per axis)

- [ ] **Watchdog on**: `odrv0.axis0.config.enable_watchdog = True` and `odrv0.axis0.config.watchdog_timeout = 0.1` (seconds). Every Set_Input_Torque, Set_Input_Vel or Set_Input_Pos feeds it, so if this host crashes, hangs or loses the cable, the axis disarms by itself with `WATCHDOG_TIMER_EXPIRED`. The demo cannot be stopped cleanly with Ctrl-C, so this is what stops the motor.
- [ ] Current and velocity limits low for the first test (`config.motor.current_soft_max`, `controller.config.vel_limit`).
- [ ] `odrv0.save_configuration()`.

## 4. Host bus

```bash
sudo ip link set can0 up type can bitrate 1000000 sample-point 0.875 txqueuelen 1000
ip -details link show can0        # state ERROR-ACTIVE, bitrate 1000000
candump can0 -xct z               # one heartbeat per node every 100 ms
```

- [ ] The ODrive uses a fixed 87.5 % sample point; match it on the host. A different bitrate on host and axes shows up as bus errors in `ip -s link show can0`.
- [ ] Each node shows a heartbeat (`001`, `021`, `041`) and encoder estimates (`009`, `029`, `049`) at the configured rate. Idle axes report state 01, for example `001  [8]  00 00 00 00 01 00 00 00`.
- [ ] Turn a shaft by hand: its encoder estimate bytes change (two little-endian floats, turns and turns/s).
- [ ] Bus load stays modest: three axes at 500 Hz is about 30 to 40 % of 1 Mbit/s.

## 5. Arm the axes

Either let the demo do it with `--odrive-arm`, or by hand (the same frames):

```bash
cansend can0 00B#0100000001000000   # node 0 Set_Controller_Mode: torque control, pass-through input
cansend can0 007#08000000           # node 0 Set_Axis_State: closed loop control
# repeat with 02B/027 for node 1 and 04B/047 for node 2
```

- [ ] Each heartbeat now ends `... 08 00 00 00` (state 8 = closed loop) with `Axis_Error` (the first four bytes) all zero. The loop treats any other state, or any non-zero error, as a fault and e-stops.
- [ ] The axes hold no torque and do not move (zero torque is commanded until the loop starts).

## 6. Loop dry run, no motion

```bash
cargo build --release --features socketcan --bin control_loop_demo
target/release/control_loop_demo --can can0 --odrive 0,1,2 --max-torque 0 --seconds 3 --jsonl /tmp/odrive_dry.jsonl
```

- [ ] Output ends `safety : Running`, with few deadline misses. Feedback is arriving every cycle and zero-torque commands are accepted.

## 7. First motion

- [ ] `--max-torque 0.2 --seconds 3` (N·m; raise it in small steps). The demo steps each joint to 1.0, -0.5 and 0.25 rad after 0.2 s using PD gains tuned for the simulated plant: a real motor may oscillate. Kill the power or let the watchdog stop it if it does.
- [ ] Joints move the expected direction. If one runs backwards, fix the sign in the ODrive configuration, not in the loop.
- [ ] Gear ratios: the encoder estimate is in turns of the *load* encoder as configured on the axis, so the loop's radians are the joint's radians only if the axis is configured that way.

## 8. Fault drills (each must end in an e-stop)

- [ ] **Cable pull**: unplug CANH while the loop runs. Expect `Estopped (StaleSensor ...)` in the demo output and, within the watchdog timeout, the axes disarming.
- [ ] **Axis error**: while running, `cansend can0 002#` (Estop to node 0). The heartbeat then carries `ESTOP_REQUESTED` (`00 00 00 02`), and the demo e-stops with `SensorError`.
- [ ] **Heartbeat loss**: stop the heartbeat only, not the encoder estimates (for example set `odrv0.can.config.heartbeat_msg_rate_ms = 0` over USB while the loop runs). Expect `Estopped (SensorError ...)` about 350 ms later. The same drill runs without hardware as `control_loop_demo --sim-odrive heartbeat`.
- [ ] **Process kill**: `kill -9` the demo. The ODrive watchdog disarms the axes within the configured timeout.
- [ ] **Recovery**: `cansend can0 018#00` (Clear_Errors, node 0; `038#00` and `058#00` for the others), then arm again (step 5). The loop never clears errors or re-arms by itself.

## 9. Rehearse without hardware

- [ ] `control_loop_demo --sim-odrive step`, `heartbeat` and `axis-error` drive the same codec and loop against a simulated axis; `soak --sim-seconds 3600` repeats the run compressed. Compare their numbers with your first real run.

## 9b. Several axes on one bus

- [ ] Pass the real `--bitrate` with `--odrive`: the run is refused if the worst-case load (every axis's command, estimate and heartbeat stream at stuffed frame length) is over `--max-util` (default 0.7), and the error names the axis count or loop rate that fits. Leave the headroom: retries, e-stop bursts and other nodes use it.
- [ ] Choose the fault policy per form factor: all axes (default) for anything where one dead joint makes the others unsafe; groups only where the groups are mechanically independent. It covers axis errors, lost heartbeats and lost encoder estimates.
- [ ] Fault-to-e-stop latency is set by the drives' cyclic message intervals (`axis.config.can.heartbeat_msg_rate_ms` and `encoder_msg_rate_ms`, firmware defaults 100 ms and 10 ms, 0 disables). At the defaults an axis error takes up to about 100 ms. For under 20 ms set 6 and 5 on every axis (`--detect fast`), run with the same values, and read the detection bounds the demo prints; do not use the cyclic Get_Error message, which is the same word as the heartbeat's `Axis_Error` in an equally long frame. The faster frames cost bus time, so the budget check refuses what no longer fits (for example 12 axes at 500 Hz).
- [ ] Fault drill per axis: unplug one axis's heartbeat source and trip one axis's error, and check the other axes' response matches the policy you chose.

## 9c. Several buses and CAN FD

- [ ] With more axes than one bus carries (`fleet-plan --axes N --buses K --detect fast` prints the split and each bus's worst-case load), give each CAN interface its own contiguous block of node ids as the plan assigns them: the first block on the first interface, the next on the second, and so on. A config that does not fit is refused with the number of buses it needs.
- [ ] Every bus needs its own termination and wiring. An e-stop is one frame per axis on that axis's own bus, so a dead interface cannot carry its axes' e-stop frames: drill it by unplugging one bus, and check that a fault on another bus still stops its axes and that the loop stops the rest once feedback from the unplugged bus is lost.
- [ ] CAN FD: the ODrive CAN docs list FD as supported by CANSimple on Pro, S1 and Micro from firmware 0.6.10 (use 0.6.12 or newer: 0.6.10 and 0.6.11 could go bus-off with FD frames present). It is off by default: `can.config.tx_brs = True` sends every message as FD with bit-rate switching, and `can.config.data_baud_rate` (experimental; an integer divisor of 10 Mbit/s within the hardware's limits, 10 Mbit/s on Pro only; arbitration at most 1 Mbit/s) sets the data phase. This crate only plans with it (`BusBudget::fd`, `fleet-plan --fd-data-bitrate`); its driver and simulator send classic frames, so FD cannot be used from the loop yet.

## 10. Before raising limits

- [ ] Run `cargo run --release --example jitter_soak -- --seconds 60` on the target computer (isolated CPUs, `--rt` for the demo) and read the `--jsonl` reports (`control.loop_report/1`) and stderr alerts.
- [ ] Record the firmware version (`odrv0.fw_version_major`, `_minor`, `_revision`) and node-id mapping next to the report.

## Not covered yet

An FD-capable driver (FD is only planned arithmetic here), automatic error clearing and re-arming, calibration over CAN, gear-ratio and sign configuration in the loop, and boards other than ODrive Pro, S1 and Micro.
