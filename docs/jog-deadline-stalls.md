# Commission-jog deadline misses on shared CI runners: evidence and decision

Decision: no change to the jog, the safety limit or the vcan gate. A jog fails when the safety watchdog sees more than 5 consecutive deadline misses ('max_consecutive_overruns' in src/safety.rs), i.e. a stall of about 5 ms at the jog's 1 kHz period. That limit is the product's own safe-stop bound, so a CI pass criterion looser than it would test something else.

## Tally

The vcan job's 'jog_host' lines from the last 11 completed runs of main (cca1d9f to d555cff, 20 consecutive demo runs each, about 13 jogs per run): 2614 jogs.

| Worst wake lateness of a jog | Jogs |
|---|---|
| 1 ms or more | 10 |
| 3 ms or more | 5 |
| 4 ms or more | 3 |
| 5 ms or more | 2 (9b29b53 run 10: 5.05 ms, streak 5, passed; d555cff run 18: 5.98 ms, streak 6, failed) |
| 6 ms or more | 0 |

One jog failed (run 49257379275, d555cff, run 18, joint 2, pinned CPU 3). The earlier red run 49245522371 (626deb5) was not a jog stall: its step aborted under 'bash -e' before any run finished, fixed in 1c0446d.

## What the counters say about a stall

Every one of the ten slow jogs was a single late wake, not a stretch of lateness: the lateness histogram has exactly one cycle above 1 ms ([357,0,0,0,1] for the failed jog). The failed jog's thread spent 25 us runnable and waiting for a CPU ('thread_run_delay_us'), had 0 involuntary context switches, and its CPUs gained 0 steal ticks and 0 softirq ticks. Real-time scheduling, mlockall and the CPU pin were all granted ('rt_status'). So the kernel was never holding the thread back: the thread was woken late, which fits the virtual CPU not running for a few milliseconds beneath the guest (these runners do not report steal). Nothing inside the guest can shorten that: mlockall, pinning and the SCHED_FIFO priority are already in place, and a thread that is woken late has no run delay to remove. isolcpus cannot be set on a hosted runner, and a different timer call would be woken at the same late instant.

## Why not loosen it

On real hardware a single 6 ms stall of a 1 kHz loop is a real fault, and the watchdog must e-stop; it did exactly that here. Raising the limit, or retrying a jog that tripped it on a host that granted real-time scheduling, would hide that on the bench. The fallback retry stays for hosts without real-time scheduling only.

## What it costs

About one jog in 500 has a stall of 3 ms or more (5 of 2614) and two in 2614 reach 5 ms. With about 260 jogs in a 20x gate, an occasional red run is expected from this alone: 1 of 11 runs in this window. A red run whose only failure is a 'jog_host' line like the one above (one late wake, run delay near zero, no steal or softirq, ok:false) is the host's stall, not the code; any other failure is not covered by this note.

## Still open

Run the vcan job on a runner that reports steal time, or on the bench machine with the loop on an isolated CPU, to confirm the stall is outside the guest. That cannot be done from a hosted runner.
