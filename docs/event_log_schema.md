# Event log schema: control.events/1

One JSON object per line (JSON Lines, UTF-8, newline-terminated). Every line carries "schema": "control.events/1".
Readers must reject a different major version; fields are only ever added within a major, so readers ignore unknown fields.
The log is written by a logger thread. The control thread only builds fixed-size records and offers them to a bounded queue
without waiting; when the queue is full the record is dropped and counted, and the logger writes one final
{"schema":"control.events/1","event":"dropped","count":N} line if anything was dropped.

## Common fields

| field | type | meaning |
|---|---|---|
| schema | string | "control.events/1" |
| event | string | one of the event names below |
| cycle | integer | control cycle, counted from 1 at the first sensor read |
| t_ns | integer | nanoseconds since the log was started |
| joint | integer | joint index |
| position_rad | number or null | measured position, rad |
| velocity_rad_s | number or null | measured velocity, rad/s |
| torque_nm | number or null | measured torque (iq scaled), N m; null where the drive reports none |
| state | integer | drive state word (CiA 402 statusword), 0 where unknown |

A non-finite measurement is written as null.

## Events

| event | extra fields | meaning |
|---|---|---|
| telemetry | | periodic sample of one joint, one every telemetry_every cycles (configurable) |
| comm_loss | | no new feedback for stale_cycles reads, or the read failed; once per episode per joint |
| quick_stop | | the drive state changed into Quick stop active (CiA 402 statusword bits 0x6F = 0x07) |
| state_change | from, to | the drive state word changed |
| emergency | code | a CANopen emergency frame (0x080+node); code is its error code |
| jam | | the joint moved a little and then stopped while pushing: still (below still_rad_s) and pushing (torque or command at least push_nm) for still_cycles cycles, having travelled more than pinned_rad |
| hard_stop | | as jam, but the joint stayed within pinned_rad of where it was when it stopped moving: pinned against a mechanical end |
| dropped | count | records lost because the logger fell behind |

Jam and hard stop are heuristics over measured motion and torque, not drive signals; the thresholds are in Watch.
