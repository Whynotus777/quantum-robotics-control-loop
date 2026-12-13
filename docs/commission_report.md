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

A drive that offers no host-silence reaction this crate can configure or observe (RMD today) reports `unsupported` for `host_silence` and the verdict is `fail`: commissioning does not pass what it could not prove. A jog that moves a joint less than 0.02 rad fails, so a joint that never moved cannot pass. Nothing here was run on real hardware.
