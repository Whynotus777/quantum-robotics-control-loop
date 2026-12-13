# Real-time bring-up (SCHED_FIFO, isolated CPU, PREEMPT_RT)

This is the checklist for running the control loop in real-time mode (`--rt`) on a target computer, and the measured effect of that mode on the development box, which could not grant any real-time privilege.

## What `--rt` does

`control_loop_demo --rt [--rt-prio 80] [--rt-cpu N]` calls `rt::enter` on the loop thread (after helper threads exist, so only the loop is real-time):

| Step | Call | If denied |
|---|---|---|
| Real-time priority | `sched_setscheduler(SCHED_FIFO, prio)` | warning, normal scheduling |
| No page faults | `mlockall(MCL_CURRENT \| MCL_FUTURE)`, 256 KiB of stack touched, stats buffers pre-faulted | warning, buffers still pre-faulted |
| CPU pinning | `sched_setaffinity` to `--rt-cpu` (default: last allowed CPU) | skipped without SCHED_FIFO (below) |
| Sleeping | `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` to each release, then a spin of `--spin-us` | always available |

Each denied step prints one JSON line to stderr (`"event":"rt_degraded","step":"sched_fifo",...`) and the demo prints one `rt :` line saying what was granted. Check that line on every new host: **`SCHED_FIFO 80 granted; mlockall granted; pin to cpu N granted`** is the only state that counts as real-time.

## 1. Kernel

- [ ] A PREEMPT_RT kernel: Ubuntu Pro `realtime-kernel`, Debian `linux-image-rt-amd64`, or a mainline 6.12+ build with `CONFIG_PREEMPT_RT=y` ("Fully Preemptible Kernel (Real-Time)").
- [ ] `uname -v` contains `PREEMPT_RT` and `cat /sys/kernel/realtime` prints `1`.
- [ ] Leave `kernel.sched_rt_runtime_us` at its default 950000: it stops a runaway FIFO thread from freezing the machine. Do not set it to -1 on a machine you cannot power-cycle.

## 2. Isolate a CPU (example: CPU 3 of 4)

- [ ] Add to `GRUB_CMDLINE_LINUX` in `/etc/default/grub`: `isolcpus=domain,managed_irq,3 nohz_full=3 rcu_nocbs=3 irqaffinity=0-2 processor.max_cstate=1 intel_idle.max_cstate=0`; then `sudo update-grub && sudo reboot`.
- [ ] `cat /proc/cmdline` shows the options and `cat /sys/devices/system/cpu/isolated` prints `3`.
- [ ] Run the loop with `--rt-cpu 3`. An isolated CPU only runs what is pinned to it, which is what makes pinning safe.

## 3. Move interrupts off it

- [ ] `sudo systemctl disable --now irqbalance` (it undoes manual placement).
- [ ] `irqaffinity=0-2` above sets the default; verify with `cat /proc/irq/default_smp_affinity` (expect mask `7`) and `grep . /proc/irq/*/smp_affinity_list`: nothing should list CPU 3 (per-CPU timer and IPI interrupts excepted).
- [ ] The CAN controller's interrupt (`grep can /proc/interrupts`) must be on a housekeeping CPU, `echo 0 | sudo tee /proc/irq/<n>/smp_affinity_list`. On PREEMPT_RT its handler thread runs at priority 50, below the loop's 80, so it must not share the loop's CPU.

## 4. Allow the loop's user to use it

- [ ] `sudo groupadd -f realtime && sudo usermod -aG realtime "$USER"`, then `/etc/security/limits.d/99-realtime.conf`:

  ```text
  @realtime  -  rtprio   99
  @realtime  -  memlock  unlimited
  @realtime  -  nice     -20
  ```

- [ ] Log in again; `ulimit -r` prints `99` and `ulimit -l` prints `unlimited`.
- [ ] As a systemd service use `LimitRTPRIO=99`, `LimitMEMLOCK=infinity`, `CPUAffinity=3` (or `AmbientCapabilities=CAP_SYS_NICE CAP_IPC_LOCK`). For a bare binary: `sudo setcap cap_sys_nice,cap_ipc_lock+ep target/release/control_loop_demo`.
- [ ] In a container: `--cap-add SYS_NICE --cap-add IPC_LOCK --ulimit rtprio=99 --ulimit memlock=-1 --cpuset-cpus 3`. Some sandboxes and VMs refuse SCHED_FIFO even to root (see the measurements).

## 5. Verify before trusting it

- [ ] `cyclictest -m -p95 -a3 -t1 -i200 -D10m` (from `rt-tests`) on the idle, isolated CPU: the maximum should be well under the loop period (2 ms at 500 Hz); tens of microseconds is typical on a tuned RT kernel.
- [ ] `control_loop_demo --rt --rt-cpu 3 --hz 500 --seconds 60 --jsonl rt.jsonl` prints all three steps granted, and `jitter_p99_us` and `deadline_misses` in the report stay inside the alert limits (p99 jitter under 10 % of the period, misses under 0.1 %).
- [ ] Add `--cpu-time` to see the tick's real compute (thread CPU time) next to wall-clock exec: on this repo's paths it is a few microseconds, so any miss above that is scheduling, not work.
- [ ] `scripts/rt_compare.sh 80 4` repeats the with/without comparison on your host under load (`RUN_PREFIX` can grant capabilities, `RT_CPU`, `LOAD_CPUS` and `REPS` tune it).

## Measured on the development box

The box is an 8-vCPU Firecracker-style microVM (kernel 6.12, `PREEMPT_NONE`, no RT patch) shared with other agents.

- **Privileges were not granted.** `SCHED_FIFO` returned EPERM for the normal user, for a user holding CAP_SYS_NICE (`setpriv`), and for root (`sudo chrt -f 1 true` fails too; SCHED_RR also fails, SCHED_BATCH and SCHED_IDLE work). `mlockall` returned ENOMEM (memlock limit 8 MiB). Pinning works unprivileged. So the "RT" runs below are absolute-deadline sleeping plus pre-faulted buffers only.
- **The box was saturated by other tenants during every comparison**: CPU pressure (PSI `some avg10`) was 92 to 98 % before each run, load average 25 to 36, and the load came from other agents' jobs, not from the background load below. There was no quiet window in more than an hour of waiting.

Setup: the compressed simulated-ODrive soak (500 Hz at x4 compression, so a 2000 Hz loop; 40 simulated seconds each), background load of one busy worker per CPU on CPUs 0 to 3 (`scripts/stress.sh`: `yes` and `dd` alternating, a stress-ng stand-in), loop on CPU 7, four alternating baseline / RT pairs. Each row is one run.

| run | baseline miss % | baseline p50 / p99 / max jitter | RT mode miss % | RT p50 / p99 / max jitter |
|---|---|---|---|---|
| 1 | 99.98 | 486 ms / 1582 ms / 1605 ms | 87.45 | 11 ms / 674 ms / 716 ms |
| 2 | 92.28 | 126 ms / 666 ms / 697 ms | 87.63 | 14 ms / 836 ms / 878 ms |
| 3 | 89.77 | 20 ms / 396 ms / 415 ms | 98.56 | 909 ms / 1147 ms / 1168 ms |
| 4 | 78.53 | 3.6 ms / 372 ms / 406 ms | 74.76 | 2.8 ms / 62.5 ms / 80 ms |
| median | 91.0 | 73 ms / 531 ms / 556 ms | 87.5 | 13 ms / 755 ms / 797 ms |

Reading: with other tenants saturating every vCPU, the loop is starved for hundreds of milliseconds in both modes and the two columns overlap, so the numbers show **no measurable benefit** from absolute sleeping and pre-faulting alone. Without SCHED_FIFO nothing can fix that: a normal-priority thread only gets a fair share of a contended CPU.

Two earlier measurements on the same box frame it:

- **Unloaded by me, host moderately busy** (a one-hour simulated soak, same rate and compression, default mode): 7.2 % deadline misses, jitter p99 5.5 ms, max 93 ms, no e-stop. This is the best the box did without real-time mode.
- **Pinning without SCHED_FIFO makes it worse.** Five pairs with the loop pinned to CPU 7 but no FIFO (host PSI 15 % over 10 s, 60 % over 60 s at the start): median miss 48.6 % unpinned vs 56.3 % pinned, because a pinned normal thread cannot migrate off a CPU that other work lands on. `rt::enter` therefore skips pinning when SCHED_FIFO is denied and says so in its warning.

What these numbers do not show: the effect of a granted SCHED_FIFO on an isolated CPU, which is the configuration that gives real-time behavior. Repeat `scripts/rt_compare.sh` on the target computer after section 4.
