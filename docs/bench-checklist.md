# Bench checklist: the first day with real drives

Each step must pass before the next; any doubt, cut power. The script that does steps 4 to 6 is `scripts/can_bringup.sh` (`--dry-run` shows every command first).

**Before power**
1. E-stop button in reach, wired to cut drive power (not only the host). Joint free to turn, nothing attached that can fall or pinch, the rig clamped down.
2. Bus wired as one line with 120 ohm at both ends (about 60 ohm across CAN-H and CAN-L, power off). Each drive has its own CAN id and the bus bit rate, and its feedback rate set to the loop rate (default 200 Hz).
3. The adapter is the one you think: `ip -details link show` names its driver (`gs_usb` candleLight/CANable, `peak_usb` PEAK, `mttcan` the Jetson). FD needs an FD adapter and FD drives; otherwise pass `--classic`.

**Power on, bus only**
4. `scripts/can_bringup.sh --if can0 --bitrate 1000000 [--fd-data 5000000]` must end with the link ERROR-ACTIVE at the bit rates asked for. BUS-OFF or ERROR-PASSIVE means termination, bit rate or wiring: fix that first.
5. `candump` shows each drive's frames (ODrive heartbeats, generic or servo feedback). The scan lists the ids each vendor's codec decodes. AK MIT and RMD drives answer only when commanded, so they show up in step 6 rather than here.
   With a layout file, `scripts/can_bringup.sh --if can0 --layout robot.layout` also runs `bus_scan`: each ODrive is asked its version and the bus is compared with the layout. Idle RMD drives answer its read-status query and CANopen nodes their identity read (objects 0x1000 and 0x1018); AK and generic drives still show only while they stream. For a CiA 402 servo set the drive's factor group to the units in `can/cia402.rs` and confirm the PROFILE line shows 402 before anything is enabled. Resolve every MISSING, EXTRA, MISMATCH, ERROR, PROFILE or FIRMWARE line before step 6; it exits non-zero while any remains.

**First motion (one joint, drive unloaded)**
6. `scripts/can_bringup.sh --if can0 --vendor ak-servo --id 1 --confirm-first-motion`. Defaults: 0.2 N m cap, a 0.1 rad step, stop if the joint strays 0.5 rad. The test freezes the sensor and requires the watchdog to e-stop exactly once with no further commands before anything is sent to the joint. It then moves the joint 0.1 rad and back and always ends with an e-stop frame. A PASS line prints the furthest the joint went.
7. After a stop, ODrive keeps the e-stop latched until its errors are cleared; AK and generic drives resume on the next command.

**Only after a clean PASS**
8. Calibrate each joint (layout keys `offset`, `dir`, `min`, `max` and `home=` with `home_speed`, `home_torque` and `home_timeout`), run the loop at `--hz 200` with torque caps still low, and pull the CAN cable once to see the e-stop.
9. Raise the cap in steps. Re-run step 6 after every wiring, firmware or bit-rate change.

What this does not cover yet: no codec reads an encoder index flag, so `home=index` is rejected at layout load; homing and its overcurrent abort are verified on a simulated drive and on vcan, not on real hardware, and the ODrive Iq stream needs the firmware's own endpoint id for `axis.config.can.iq_msg_rate_ms`. The trip check in step 6 uses a recording motor, so it proves the watchdog logic and the e-stop path in the build; the e-stop frame itself is sent at the end of the move.
