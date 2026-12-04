# Real-time scheduling and per-thread measurement

Decision: ADR-033 decision 6 (scheduling) and decision 7 (measurement). This page says what the
`realtime.*` keys do, which privileges they need on Linux, and how to measure their effect on the
Raspberry Pi 5 with `tools/pi5/measure_realtime.sh`.

## Threads

With `deterministic: false`, `Estimator::start()` creates the backend thread and, with
`loop_closure.enabled`, the loop thread. The front-end is not a thread of the estimator: it runs in
`run_once()` / `flush()` on the caller's thread (the replay loop of `mss_bench`, the executor
thread of `mss_node`). With `deterministic: true` there is only that thread.

| Thread | Work | Measured in `Estimator::Stats` / `bench.json` |
| --- | --- | --- |
| front-end | deskew, scan matching, keyframe decision; sequential path: also backend and loop | `scan_process_ms_*` (bench, per scan), `frontend_cpu_s` (CPU inside `run_once()` / `flush()`) |
| backend | graph update, iSAM2, keyframe store, map rebuild and publish | `backend_keyframe_ms_p50/p95/max` (per keyframe), `backend_cpu_s` |
| loop | candidates, Scan Context, ICP, gates | `loop_search_ms_p50/p95/max` (per search), `loop_cpu_s` |

On the sequential path `backend_keyframe_ms_*` includes the loop search of that keyframe and the
backend and loop CPU are part of `frontend_cpu_s`. `process_cpu_s` (bench only) is the CPU time of
the whole process during the replay, so it also holds the replay itself (reading the recording)
and the GTSAM / TBB worker threads, which no per-thread figure includes. A CPU time divided by
`replay_wall_s` is the share of one core that thread used.

## Settings

| Key | Default | Effect | Needs |
| --- | --- | --- | --- |
| `pin_cores` | `false` | pins each thread to its core below (`pthread_setaffinity_np`) | the core in the process's cpuset |
| `frontend_core`, `backend_core`, `loop_core` | 1, 2, 3 | CPU index; -1 leaves that thread unpinned | |
| `frontend_sched_fifo` | `false` | `SCHED_FIFO` on the front-end thread | `CAP_SYS_NICE` or `ulimit -r` >= the priority |
| `frontend_priority` | 50 | `SCHED_FIFO` priority, 1..99 | |
| `backend_nice`, `loop_nice` | 0 | nice value of that thread, -20..19 (0: unchanged) | a negative value: `CAP_SYS_NICE` or `ulimit -e` |
| `lock_memory` | `false` | `mlockall(MCL_CURRENT \| MCL_FUTURE)`: no page faults after start-up | `CAP_IPC_LOCK` or `ulimit -l` above the process size |

The defaults leave every thread as the OS made it. Core 0 is left for the OS, the sensor
drivers and the ROS executor's other work; the three estimator threads get one core each.

Where the settings are applied:

- the front-end: `Estimator::apply_frontend_realtime()`, called by `mss_bench` after `start()` and
  by `mss_node` in its constructor (the thread that then spins the executor);
- the backend and loop threads: by themselves, first thing after `start()` creates them. A thread
  inherits the core mask and policy of the thread that creates it, so they first leave an
  inherited `SCHED_FIFO` and, with `pin_cores` and a core of -1, take back the core mask the
  process had when the estimator was built. Calling `apply_frontend_realtime()` before or after
  `start()` gives the same result. Threads an app creates on the front-end thread after the call
  inherit its core and policy: create them before.

A setting that cannot be applied (no privilege, a core that does not exist or is outside the
cpuset, another OS than Linux) logs one warning per thread and counts in `n_realtime_failures`; the
run goes on without it. `n_realtime_applied` counts the ones that worked, so with the defaults both
are 0. Pinning and `SCHED_FIFO` do not change a deterministic result (E-02 stays bit-identical).

The kernel keeps 5 % of each second for normal threads (`sched_rt_runtime_us` 950000 of
1000000), so a busy `SCHED_FIFO` front-end cannot lock up its core. Leave that limit as it is.

## Granting the privileges on the Pi 5

Choose one:

1. Run the measurement with `sudo` (simplest for a one-off measurement; the results directory is
   then owned by root):

   ```sh
   sudo tools/pi5/measure_realtime.sh config/default.yaml <mssdata-dir> --overlay <rig.yaml>
   ```

2. Give the binary the capabilities (lost on every rebuild):

   ```sh
   sudo setcap cap_sys_nice,cap_ipc_lock+ep build/bench/mss_bench
   ```

   A binary with file capabilities ignores `LD_LIBRARY_PATH`; install GTSAM in a system library
   directory (or `ldconfig` its directory) first.

3. Raise the limits of a user or group in `/etc/security/limits.d/90-mss-rt.conf`, then log in
   again (`ulimit -r` shows 95 afterwards):

   ```
   <user>  -  rtprio   95
   <user>  -  nice     -10
   <user>  -  memlock  unlimited
   ```

   For a systemd service set `LimitRTPRIO=95`, `LimitNICE=-10` and `LimitMEMLOCK=infinity`
   instead (the limits file does not apply to services).

Check with `ulimit -r -e -l` and `getpcaps $$`; the measurement script prints both at its start.

## Measuring on the Pi 5

Build `mss_bench` on the Pi (`colcon build --parallel-workers 2`, or the CMake build of `bench`),
convert one recording with `tools/bag_to_mssdata.py` (on the desktop is fine: copy the `mssdata`
directory), then on the Pi from the repository root:

```sh
tools/pi5/measure_realtime.sh config/default.yaml <mssdata-dir> --overlay <rig.yaml> \
  --bench <path>/mss_bench --pace 1
```

It runs five cases at the sensor rate (`--pace 1`; faster replays measure a front-end that runs
ahead of the backend, see ADR-033 decision 8):

| Case | `mss_bench` flags |
| --- | --- |
| `seq` | `--mode sequential` (one thread, the v1 path) |
| `seq-pin-fifo` | `--mode sequential --pin-cores --sched-fifo` |
| `thr` | `--mode threaded` (front-end, backend, loop threads) |
| `thr-pin` | `--mode threaded --pin-cores` |
| `thr-pin-fifo` | `--mode threaded --pin-cores --sched-fifo` |

`--cases thr,thr-pin-fifo` runs a subset. Each case takes the recording's duration, so a 3-minute
recording needs about 15 minutes for all five. To see the effect of load, run a second time with
`stress-ng --cpu 1 --taskset 0` (or a running ROS graph) in another terminal.

Outputs, under `results/realtime/<date-time>/` (or `--out DIR`): `environment.txt` (kernel, cores,
limits, capabilities), one `mss_bench` output directory and log per case, and `table.txt`, the
table it also prints:

```
        case  fe p50  fe p95  fe max  be p50  be p95  be max  lp p50  lp p95  lp max  cpu fe  cpu be  cpu lp  cpu all  drops  rt ok/fail
         seq     ...
```

- `fe`: wall time per scan of the front-end (`scan_process_ms_*`, ms). This is the latency that
  matters for the pose output; compare p95 and max between the cases.
- `be`, `lp`: wall time per backend keyframe and per loop search (ms).
- `cpu fe/be/lp/all`: CPU time as % of one core over the replay (`all`: the whole process).
- `drops`: scans, keyframes, loop requests and backend updates refused; at `--pace 1` it should be
  0. A non-zero count in a threaded case means a thread could not keep up.
- `rt ok/fail`: realtime settings applied / failed. `fifo` cases with `x/1` (or more) failures ran
  without `SCHED_FIFO`: grant the privilege (above) and run again.
