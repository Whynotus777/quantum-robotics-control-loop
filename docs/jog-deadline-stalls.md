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

## Late wakes: what the loop already does (round 44)

The first failing jogs with a 'phases' block (run 49335941649, five failing jogs, all with a clean pre-flight of 0 late wakes in 3000) show the stall inside the reply wait: a 'ppoll' with a 250 us timeout returned 2.3 to 7.3 ms late (wait max 2277, 4674, 7316, 5878 and 2645 us; send, receive and compute stayed under 25 us in the slowest cycle of every jog). The wake from the loop's own sleep was late too in the same jogs (7913, 5737, 3727, 2471 and 4074 us), steal and involuntary switches were 0 and thread run delay was 128 us or less. A timer firing milliseconds late with the thread never runnable is the host not delivering the wake, the same host-stall class as above, now seen at the poll as well as at the sleep.

What the loop does about it, tested on virtual time in 'tests/late_wake.rs':
- A poll that overshoots ends that cycle's reads at once: the read budget (0.59 of the period) stops the burst after the late read, so a 2.3 ms overshoot costs a 2.8 ms cycle (the read before it and the late one) and two missed periods, not the 4 ms or more of finishing the burst. Nothing further can be saved: the time is already gone.
- A stall counts one missed period per period it swallowed. 5.4 ms passes with a streak of 5, 5.9 ms is a streak of 6 and the watchdog's stop (more than 5). So a single 7.9 ms stall is a streak of 7 on its own; the streak of 7 in the failing jog above is that one stall, not a cascade of cycles each running long.

So a late wake cannot be made harmless without moving the stop bound: skipping work after a late wake does not give the time back, and not counting the swallowed periods would hide a real stall on the bench. The decision above stands. What changed is the evidence: each 'jog_host' line now also carries the stop reason ('stop': the watchdog's reason, or null), so a stale-feedback stop and a deadline-miss stop can be told apart without the failure text.


## Round 56: the failure now says whether it is the host

The commissioning jog's failure text now ends with one line from the host counters taken around that jog ('HostLoad::stall_brief'): steal and softirq ticks over all CPUs, the thread's run delay, its involuntary context switches, the number of wakes of 1 ms or more and the worst wake, and a verdict: "fits a host stall" when there is exactly one wake of 1 ms or more, the thread was runnable for under 1 ms and no CPU gained a steal or softirq tick, otherwise "does NOT fit a host stall: look in the code". Before this the commission_vcan failure showed only the lateness histogram, so the counters this note relies on had to be fetched from the 'jog_host' line in the step log (and were missing for the CiA 402 case in run 49404180440).

The latest red, run 49404180440 (vcan functional, 'commission_vcan' case cia402, joint 1, before this line existed): lateness [1385, 1, 0, 0, 1], wake jitter max 5813 us, longest overrun streak 6, stage max sense/control/actuate 345/0/20 us. One wake of 5.8 ms and nothing else late: the same single-late-wake shape as every earlier red, and the re-run of that job passed.

Is the limit too tight for a 1 kHz loop on these runners? The streak limit is the safe-stop bound (more than 5 consecutive misses, about 5 ms), not a tuning of the jog. The runner's stalls of 5 ms and more are rare (2 of 2614 jogs in the earlier tally, plus the recurrences since) but they are not the loop's lateness distribution: the loop is on time in all but that one cycle, and the stall does not shrink under a looser limit, it only moves the point at which a longer stall (7.9 ms was seen) trips it. A real 6 ms stall of a 1 kHz loop must stop the axes. So the limit stays at 5, the vcan gate stays as it is, and a red whose jog line says "fits a host stall" is re-run once. A red that says "does NOT fit" is not covered by this note. What would change the decision: a 'does NOT fit' verdict (steal, softirq or run delay present) or a stall that shows in a pre-flight with the loop idle, which would point at the runner rather than the jog.

## Round 75: a runner stall after a passing pre-flight is retried, a controller miss is not

Main run 49477559738 (d1770ea) went red twice in the demo job on a runner that passed its probe (run 16: DeadlineMisses, wait phase 6.8 ms, control stage 3 us; run 18: StaleSensor, feedback 7.0 ms old). Their line said "does NOT fit a host stall" only because the wake metric of that commit did not yet count a poll that woke late. A jog stopped by missed deadlines is now run again, also where SCHED_FIFO is granted, when its timing shows a runner stall: control stage under 50 us and a worst wake over 1 ms ('hostload::runner_stalled', tagged in the message). A miss with long compute or no late wake still fails the jog; StaleSensor is never retried. A pre-jog re-probe was not chosen: it can pass and the stall still follow, while the jog's own timing is the evidence. 'wait_overruns' now counts wakes more than 1 ms past the timeout (a normal timeout wakes 20 to 70 us late).

## Round 76: a stale-sensor stop names the side that stalled, and is retried only if the feedback came back

Run 18 of main run 49477559738 (StaleSensor, feedback 7.0 ms old, any frame 0.5 ms old, wake jitter 95 us) said nothing about which side stalled. The sensor spy now also keeps the longest a joint's feedback frame sat between its kernel arrival stamp (on vcan that is the drive sim's send) and the read that returned it. The stop line names the loop/runner side when a frame waited 1 ms or more or the timing shows a runner stall ('runner_stalled'), and otherwise the drive sim/bus side (the loop read promptly and the frames were not there). After the stop the jog listens 100 ms for the joint's feedback: if it comes back the stop is tagged "stall ended" and the jog is run again; a drive that stays silent is a fault and is not retried. 'stall_brief' also uses 'runner_stalled', so a stall inside a ppoll is labelled "fits a host stall".

## Round 82: the 90 ms "backlog" in a StaleSensor jog stop

Run 49497862612 (r81), run 9 of the 20x vcan demo: two jog attempts stopped with StaleSensor, the third passed. The report said a feedback frame sat up to 90 ms in the socket, with no host stall.

- What the log shows at the stop: the last read was current (a frame of any kind 0.5 ms old) while the newest feedback frame was 7.7 ms old. The read was not late; the feedback frames were not there. The 90 ms is most likely the first reads of the settle, after the 150 ms trip check that leaves the socket unread, so the report's "loop side stalled" label came from that harmless first read. Not proven: no run has been reproduced.
- The read itself did have a real weakness: it took a fixed budget of frames (4 per joint), so after any idle stretch or stall it built the sample from the oldest queued frames, one cycle at a time. It now keeps reading while the frames it gets were queued before it began (at most 1024 past the budget), so the sample is from the newest frames and the "sat in the socket" figure measures only real lag. `CanSensor::leftover_frames` counts them and the stop report prints it.
- Side finding: the ODrive axis-error test used to pass because the loop read the error late; with the drain it sees it at once.
