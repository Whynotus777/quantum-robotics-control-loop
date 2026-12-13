# Bench hardware to validate the control loop on real CAN and a real-time kernel

This document scopes the smallest set of real parts that retires each assumption the simulator and the CI runner still make, with prices, vendor links, Linux drivers and totals for a minimal bench and a 6-bus bench; nothing here has been purchased.

Prices are vendor or retailer listings read on 13 Dec 2026 (euro listings converted at an assumed 1 EUR = 1.10 USD); lines marked allowance are estimates, not listings. Listings change and some show "sold out", so re-check before ordering.

## What is still assumed

| Assumption in the repo | Where it lives | What retires it |
|---|---|---|
| Drive firmware timing: 1 ms jitter and 0.5 % of frames up to 3 ms late | `--fw-jitter`, `--late-ms` | A real drive streaming the FAST periods (5 ms estimates, 6 ms heartbeats), its inter-arrival times logged against the adapter's own timestamps |
| Late frames from a descheduled drive thread | wall-clock rig | Real drives have their own clocks; the rig's threads go away |
| Wire timing: exact classic bits, FD stuffed worst case, arbitration by id, critical-instant queuing | `bus_load.rs`, `queuing.rs`, `simtime.rs` | Bus load and frame spacing read from an independent adapter on the same wire, at 1 and 5 Mbit/s |
| PREEMPT_RT scheduling latency and the loop's wake jitter | `--rt` | `cyclictest` and the loop's own jitter report on an isolated core under load |
| Kernel arrival stamps are accurate (`SO_TIMESTAMPNS`) | `SocketBus` | Compare each adapter's stamp with a second adapter's hardware stamp of the same frame |

## Host: pick one

| Part | Price | Vendor | Linux and CAN | Why |
|---|---|---|---|---|
| Beelink Mini S12 Pro, Intel N100, 16 GB / 512 GB | $339 (listings seen at $319 to $339) | [Newegg](https://www.newegg.com/p/1VK-01TK-001Y0?Item=9SIBSMJKXR9596) | Debian `linux-image-rt-amd64` or the Ubuntu Pro real-time kernel; boot with `isolcpus=2,3 nohz_full=2,3 rcu_nocbs=2,3`; CAN comes from USB adapters | A cheap x86 PREEMPT_RT host with 4 cores (2 isolated for the loop and one drive-side thread). Its firmware and SMI behaviour is exactly what `cyclictest` must measure |
| NVIDIA Jetson Orin Nano Super Developer Kit | $399 (MSRP was $249; SparkFun lists $399) | [SparkFun](https://www.sparkfun.com/nvidia-jetson-orin-nano-developer-kit.html) | PREEMPT_RT kernel per [NVIDIA's Jetson Linux guide](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/SD/Kernel/RealTimeKernel.html); the SoC's `mttcan` controller needs an external 3.3 V transceiver on the 40-pin header, but the same USB adapters below work unchanged | The arm64 host a robot would actually carry; same tests, different core. Not needed in the minimal bench |

## CAN adapters

| Part | Price | Vendor | Linux driver | Why |
|---|---|---|---|---|
| PCAN-USB FD | €278 (about $306) | [PEAK-System shop](https://shop.peak-system.com/products/pcan-usb-fd) | `peak_usb`, in mainline, SocketCAN, CAN FD | The reference: CAN FD at 1 / 5 Mbit/s, device timestamps and bus-load reporting. Doubles as a passive tap that timestamps frames independently of the host loop |
| CANable 2.0 | $35 | [Openlight Labs](https://openlightlabs.com/products/canable-2-0) | Flash the candlelight firmware to get `gs_usb` (mainline SocketCAN, CAN FD). Out of the box it is serial `slcand` firmware, which adds a serial hop and is not suitable for timing work | The cheap bus-per-axis adapter, six of them in the 6-bus bench. Its USB stamps are what the timing tests measure |
| Kvaser Leaf Light v2 (optional) | about $472 ($464 to $472 listed) | [Kvaser](https://kvaser.com/product/kvaser-leaf-light-hs-v2) | `kvaser_usb`, in mainline, SocketCAN | Classic CAN only, so it cannot test FD; useful as a third, independent stamp source to cross-check the other two. Skip it unless the first two disagree |

## Actuators (general robot form factors)

| Part | Price | Vendor | Protocol, power | Why |
|---|---|---|---|---|
| ODrive S1 + ODrive D5065 motor | $149 + $89 = $238 per axis | [S1](https://shop.odriverobotics.com/products/odrive-s1), [D5065](https://shop.odriverobotics.com/products/odrive-custom-motor-d5065) | CANSimple over classic CAN or CAN FD, 12 to 48 V (50.5 V max); **the codec this repo already implements**. Confirm the encoder pairing on the listing before ordering | The only axis the loop can drive today, and the one whose heartbeat and estimate periods (5 / 6 ms) the FAST detection assumes |
| CubeMars AK70-10 | $398.90 | [CubeMars store](https://store.cubemars.com/products/ak70-10) | Vendor servo and MIT-style frames on classic CAN (see the [driver manual](https://img.cubemars.com/products/cubemars-product-parameter/AK-Series-Driver-and-Control-Manual-v1.0.14.pdf)); the listing shows 48 V operating, so confirm the voltage and torque figures there | A different vendor's frame set, and per the manual command-driven replies rather than free-running streams: its codec is written from the manual (`src/can/cubemars.rs`, MIT mode; servo mode in `src/can/ak_servo.rs` with 29-bit extended ids) and untested on hardware; it shows how far the stream model generalises beyond ODrive. Common in legged and arm robots |
| MyActuator RMD-X8 (1:9, 25 N.m peak, MC-X-300-O driver) | $376.50 sale, $568.70 regular, tariffs included | [RobotShop](https://www.robotshop.com/products/my-actuator-rmd-x8-pro-v2-can-bus-bldc-actuator-w-19-reduction-mc-x-300-o-driver) | Vendor CAN protocol (id 0x140 + node), 24 to 48 V | A third protocol and a heavier actuator; its codec is written from the protocol document (`src/can/myactuator.rs`) and untested on hardware; it checks that per-bus capacity holds when the replies are larger and command-driven |

None of these needs a Linux driver: they are CAN nodes. Only the adapters do.

## Power, wiring, safety

| Part | Price | Vendor | Why |
|---|---|---|---|
| Mean Well LRS-350-48 (48 V, 350 W) | about $36 ($29 to $43 listed) | [TRC](https://www.trcelectronics.com/products/mean-well-lrs-350-48), [Bravo](https://www.bravoelectro.com/lrs-350-48.html) | One 48 V rail covers all three actuator families (ODrive 12 to 48 V, AK70-10 and RMD-X8 24 to 48 V). One supply for the minimal bench, two for six axes. Bench torque is limited in software, so the supply is not sized for stall |
| 120 ohm resistors, 1/4 W | $5 per 10 | [CTR Electronics](https://store.ctr-electronics.com/products/120-ohm-axial-resistors) | One at each end of every bus, so every bus has exactly two terminations. Check 60 ohm between CAN_H and CAN_L with the power off |
| DB9 or screw-terminal CAN breakouts and twisted-pair cable | allowance $30 per 2 buses | [CSS Electronics terminators](https://www.csselectronics.com/products/terminal-resistor-can-bus) for the pre-made option | Short stubs, one shared ground, a shielded twisted pair; wiring faults look like late frames and must be ruled out first |
| DC contactor with e-stop (indicative: SD300A, 48 V) | €140 to €211 listed (about $154) | [Kit-Elec](https://www.kit-elec-shop.com/gb/power-relays/2597-sd300a-2-contactor-48v-300a-and-emergency-stop-24vco.html) | A hard power cut for the whole rail, independent of software. Check the coil voltage and rating against the PSU before ordering |
| Fuses, terminal blocks, clamps or frame | allowance $60 | any | Fuse each axis; clamp each actuator so a fault cannot move the bench |
| Powered USB 3 hub | allowance $30 | any | Only for the 6-bus bench: six adapters need more ports than the mini PC has. A hub adds USB latency, so run the same test with the adapter on a direct port and compare |

## Minimal bench: one or two buses, three axes

Two ODrive S1 axes on one bus (the codec we have), one AK70-10 on a second bus, the PCAN-USB FD on bus 0 and the CANable on bus 1. It is enough to retire every assumption in the table above for at least one axis and one bus pair.

| Item | Qty | Unit | Subtotal |
|---|---|---|---|
| Host: Beelink Mini S12 Pro (N100) | 1 | $339 | $339 |
| PCAN-USB FD | 1 | $306 | $306 |
| CANable 2.0 | 1 | $35 | $35 |
| ODrive S1 + D5065 axis | 2 | $238 | $476 |
| CubeMars AK70-10 | 1 | $399 | $399 |
| Mean Well LRS-350-48 PSU | 1 | $36 | $36 |
| 120 ohm resistors, 10-pack | 1 | $5 | $5 |
| Twisted-pair CAN cable, connectors (allowance) | 1 | $30 | $30 |
| DC e-stop contactor | 1 | $154 | $154 |
| Fuses, terminals, clamps (allowance) | 1 | $60 | $60 |
| **Total** | | | **$1,840** |

## 6-bus bench: one real axis per bus

Six buses, one real axis on each (two ODrive, two AK70-10, two RMD-X8), six CANables for the buses and the PCAN-USB FD as a passive reference tap on one of them. Six axes cannot make a bus carry 4 axes of traffic, so the 1 kHz capacity claim (4 axes per classic bus, 24 axes on 6 buses) still needs the optional emulator below.

| Item | Qty | Unit | Subtotal |
|---|---|---|---|
| Host: Beelink Mini S12 Pro (N100) | 1 | $339 | $339 |
| PCAN-USB FD (reference tap) | 1 | $306 | $306 |
| CANable 2.0 (one per bus) | 6 | $35 | $210 |
| Powered USB 3 hub (allowance) | 1 | $30 | $30 |
| ODrive S1 + D5065 axis | 2 | $238 | $476 |
| CubeMars AK70-10 | 2 | $399 | $798 |
| MyActuator RMD-X8 | 2 | $377 | $753 |
| Mean Well LRS-350-48 PSU | 2 | $36 | $72 |
| 120 ohm resistors, 2 per bus | 1 | $10 | $10 |
| Twisted-pair CAN cable, connectors, 6 buses (allowance) | 1 | $90 | $90 |
| DC e-stop contactor | 1 | $154 | $154 |
| Fuses, terminals, frame (allowance) | 1 | $120 | $120 |
| **Total** | | | **$3,358** |

Optional: a second host runs `can_sim_drive` on six more adapters tied to the same six buses to add three simulated axes per bus, so each bus carries the real 4-axis load (the traffic the `queuing.rs` analysis and the 1.75 ms command response are computed for).

| Item | Qty | Unit | Subtotal |
|---|---|---|---|
| Second host (drive emulator, runs can_sim_drive per bus) | 1 | $339 | $339 |
| CANable 2.0 | 6 | $35 | $210 |
| Powered USB 3 hub (allowance) | 1 | $30 | $30 |
| **Total** | | | **$579** |

6-bus bench with the emulator: **$3,937**.

## Which part retires which assumption

| Assumption | Retired by | How |
|---|---|---|
| Firmware jitter model, late frames | ODrive S1 axes, PCAN-USB FD tap | Log every heartbeat and estimate arrival with the adapter's own timestamp for an hour at 5 / 6 ms periods; fit the inter-arrival distribution and replace the 1 ms and 0.5 % / 3 ms figures with it |
| Other vendors' traffic shape | AK70-10, RMD-X8 | Capture their reply pattern; check the codecs written from the manuals against it; rerun the capacity table with their frame lengths and rates |
| Wire timing and bus load | PCAN-USB FD tap, CANable | Compare measured utilisation and frame spacing with `wire_bits` and `BusBudget::check` at 1 and 5 Mbit/s; the FD CRC and stuff bits finally have a measured value to replace the worst case |
| Queuing (command deadline) | Emulator add-on | Fill each bus to 4 axes, measure the lowest-priority command's wire delay, compare it with the analysed 1.75 ms |
| PREEMPT_RT latency and loop jitter | The host with an isolated core | `cyclictest` under `stress-ng` on the isolated cores, then `control_loop_demo --rt --rt-isolated` and the soak; compare the jitter report with the runner's |
| `SO_TIMESTAMPNS` accuracy and the USB hop | PCAN-USB FD vs CANable, optional Kvaser | The same frames seen by two adapters: the difference of their stamps is the adapter and USB error added to every silence measurement |

## Order of work

1. Host with an RT kernel and an isolated core; `cyclictest` first, because nothing else is interpretable without it.
2. PCAN-USB FD and one ODrive axis on a short bus: the real heartbeat and estimate timing.
3. Second ODrive axis, the CANable bus and the AK70-10: arbitration, FD at 5 Mbit/s and a second protocol.
4. Six buses and, if the capacity table is to be tested, the emulator.

Host wiring: open the sensor socket and its command handle together with `SocketBus::open_pair`. The command handle is a clone of the sensor socket, so the sensor never receives the host's own frames; a separate send socket would loop AK commands back, and some of them decode as feedback.
