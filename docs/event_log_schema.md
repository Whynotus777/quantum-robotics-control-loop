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
| jam | | the joint is still (below still_rad_s) while pushing (torque or command at least push_nm) for still_cycles cycles, away from any known stop limit it pushes toward; it may creep or be fully locked |
| hard_stop | | as jam, but within stop_margin_rad of a known stop limit in the direction it pushes: pinned against a mechanical end |
| supervisor | trigger, phase | the coordinated safe stop: phase engaged when a trigger (comm_loss, quick_stop, jam, hard_stop, emergency, operator for a commissioning drill, or tracking for a trajectory breach; on this record's joint) first fired and every joint's command became a ramp to zero velocity at its decel limit; phase stopped when every non-faulted joint is at rest (measured speed below 0.02 rad/s). The stop is latched until an accepted operator reset |
| reset | accepted | an operator reset request (stdin command reset with --safe-stop): accepted true when no joint is faulted, silent, jammed, hard-stopped or tripped, and the safe stop re-arms; accepted false when refused and the stop stays latched |
| tracking | error_rad | a periodic sample while a trajectory is followed: the joint's reference position minus its measured position (rad); position_rad and velocity_rad_s are the measurement |
| tracking_breach | error_rad | the same error past the joint's breach limit: a safe-stop trigger (supervisor trigger tracking), logged once per joint, and not again once any trigger has stopped the loop |
| dropped | count | records lost because the logger fell behind |

A still, pushing joint is a hard_stop only when a stop limit it is pushing toward is known (stops given to the logger) and it is within stop_margin_rad of it; otherwise it is a jam, whether it creeps or is fully locked.

Jam and hard stop are heuristics over measured motion and torque, not drive signals; the thresholds are in Watch.
