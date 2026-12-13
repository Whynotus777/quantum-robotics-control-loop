# Commission report (`control.commission/1`)

One JSON object written by `commission --json`, in the event log's conventions: a `schema` string first, snake_case names, one object per record. This file states what the report holds and what each exit status means.

| field | meaning |
|---|---|
| schema | `control.commission/1` |
| verdict | `pass`, `fail` or `refused` |
| exit_code | 0 pass, 1 fail, 2 refused (unknown node, id collision, declined confirm, bad layout or arguments) |
| interface, vendor | the CAN interface and the layout's drive vendor |
| dry_run | true when nothing was moved or written |
| confirmed | `typed` (operator typed y), `assumed_yes` (`--yes`, CI only) or `none` |
| stages | in order: scan, firmware, configure, confirm, jog, host_silence, safe_stop; each has `stage`, `status` (`pass`, `fail`, `skipped`, `unsupported`), `detail` and per-joint `joints` (`joint`, `id`, `status`, `detail`) |

Host silence is proven per vendor: CiA 402 drives quick-stop by themselves after the consumer time; RMD drives are given a 200 ms communication-interruption protection time (command 0xB3, protocol V4.3 section 2.31) and must echo it and then slow to under half their speed after 700 ms of silence. A drive that offers no such reaction reports `unsupported` and the verdict is `fail`: commissioning does not pass what it could not prove. The RMD protection time stays set in the drive, so the host must then keep commanding it faster than every 200 ms.

A jog that moves a joint less than 0.01 rad fails, so a joint that never moved cannot pass. Nothing here was run on real hardware.
