# ODrive flat_endpoints.json, firmware 0.6.12-1

Unmodified files published by ODrive for the current 0.6.x release, 0.6.12-1 (released 2026-07-29 per ODrive's changelog; the file index lists the builds below). Fetched on 2026-12-14 from the public release index https://api.odriverobotics.com/releases/firmware/index (the master channel's newest entry, "0.6.12-1"); each file is at https://odrive-cdn.nyc3.digitaloceanspaces.com/releases/firmware/<content id>/flat_endpoints.json.

| File | Hardware | Content id |
|---|---|---|
| flat_endpoints_0.6.12-1_hw4.4.58.json | ODrive Pro (4.4-58V) | gkzAacxPDPGkNc9DcEIwbZs5ICvwgvi97UmlAbZaVPE |
| flat_endpoints_0.6.12-1_hw5.2.0.json | ODrive S1 (5.2.0, 'S1 X4') | VnyEefW1-SQW_jegH97Z21tAOSOzBjfgQTbuFOjUyPk |
| flat_endpoints_0.6.12-1_hw6.1.0.json | hardware 6.1.0 | jxtUldpKhV8oGaYNWiEwERTf6BB5urO8R6cpHszBS54 |
| flat_endpoints_0.6.12-1_hw6.2.0.json | hardware 6.2.0 | Ci0T5Z_C1L4rL7cfDECQeGRBPG9W8ZjZaFDAloJPhKA |
| flat_endpoints_0.6.12-1_hw7.0.0.json | hardware 7.0.0 | hWOg3PdRjV1QVGgpF81bLOTf-ly_Q5QH52MnGOIgh3E |

Used by 'commission --endpoints bundled' (the file for the firmware and hardware the drive reports) and checked by tests/odrive_real_endpoints.rs. The ids differ between builds, so a drive on any other firmware (0.6.12 reports the same version as 0.6.12-1) needs its own file; the tool refuses a file whose version is not the drive's.
