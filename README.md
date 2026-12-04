# multi-sensor-slam

LiDAR-inertial SLAM on a factor graph with GNSS and wheel-odometry factors. C++17 core
without ROS, a thin ROS 2 Jazzy adapter, Gazebo Harmonic simulation, and a latency
benchmark that runs on a Raspberry Pi 5.

Working rules: `CONTRIBUTING.md`. Conventions: `docs/conventions.md`. Decisions: `docs/adr/`. Problems met and the rules they taught: `docs/lessons.md`.

![Teleop demo: Gazebo on the left, RViz2 with keyframes, loops and the optimised path on the right](docs/media/teleop-demo.gif)

Teleop mode (`mss_teleop`, `sim/README.md` "Teleop"): three laps of the warehouse world at 8x
speed; the keyframes appear as arrows, each accepted loop as a line with a sphere at each end,
and the optimised path is redrawn every second. At the end the gamepad saves the run (Y) and
pauses the world (Start). Full resolution: [`docs/media/teleop-demo.mp4`](docs/media/teleop-demo.mp4).

Loop after a lap of the room: [`docs/media/room-loop-demo.mp4`](docs/media/room-loop-demo.mp4)
(scenario ROOM-01, 8x speed). The robot drives once around the warehouse and back through
the start. No loop is possible on the way. The loop that closes the lap joins a new keyframe to
the first one, taken about 3 min earlier. After that, the RViz camera drops behind the robot to
show the 3D map coloured by height.

## Layout

```
core/        C++ library, no ROS (colcon package mss_core)
ros2_node/   ROS 2 adapter (colcon package mss_ros2)
mss_teleop/  drive the simulated robot, watch SLAM live in RViz2 (colcon package mss_teleop)
bench/       latency benchmark binary
mcu2d/       2D SLAM for a single-core MCU without an OS (ADR-034), host build + tests
tests/       unit, component, integration, python
sim/ eval/   Gazebo worlds; evaluation (TUM files only)
docs/        conventions, derivations, adr
docker/      deps image (GTSAM pinned) + multi-stage build
config/      default.yaml, the single source of tunables
```

## Build

Desktop or Pi5, no ROS:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release        # add -DMSS_WITH_GTSAM=OFF without GTSAM
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
```

WSL (dev machine, Ubuntu 24.04). `setup.sh` is idempotent and needs no sudo: if apt packages
are missing it prints the `sudo apt-get install` line to run, then builds Sophus and GTSAM into
`~/opt`. `build.sh` configures, builds and runs ctest; the last line is `BUILD OK: <dir>`.
Options: `--no-gtsam`, `--asan` or `--tsan` (ThreadSanitizer), `--build-dir DIR`, `--target T` (builds and tests only `T`).
The default build dir is `~/mss-build/<branch>`.

```sh
tools/wsl/setup.sh
tools/wsl/build.sh --no-gtsam   # then without --no-gtsam for the full build
```

Latency benchmark and dataset replay (no ROS). Convert a bag once, then replay it:

```sh
python tools/bag_to_mssdata.py <bag> <out> --pipeline-config config/sim/warehouse.yaml
mss_bench <default.yaml> <mssdata-dir> [--overlay x.yaml] --out DIR [--map-out FILE.pcd] [--pace X]
```

`--out` is required; `DIR` receives `est.tum` and `bench.json`, and a summary table goes to
stdout. `est.tum` has one line per scan that produced an estimate; there are none before the
IMU static initialisation, which needs `imu.init_window_s` of still IMU data before a scan.
Besides the record and drop counts, `bench.json` reports `n_keyframes`, `n_match_failures`,
`n_skipped_scans` (scans without an estimate), `n_uncovered_scans` (of those, no IMU up to
the scan end at end of data), `n_map_rebuilds`, `n_degenerate_keyframes` (keyframes whose LiDAR factor has a flagged
direction) and `n_degenerate_rot_keyframes` (of those, with a flagged rotation direction), `n_gnss_factors`, `n_odom_factors`,
`n_map_points` (VoxelMap points at the end) and `n_map_spacing_replaced` (points refreshed in
place by `map.min_point_dist_m`, summed over rebuilds; every rebuild re-inserts the keyframe
window, so it grows with `n_map_rebuilds` and is not a map-quality figure). Exit codes: 0 success; 2 usage, config, dataset or output error; 3 the replay finished
but some records were not processed (dropped or rejected, see `bench.json`). Format:
`docs/mssdata_format.md`, decision: `docs/adr/014-bench-dataset-format.md`. After the replay
`DIR` also receives `kf_opt.tum` (the stored keyframes at their optimised poses; GTSAM builds)
and `loops.csv` (`t_i_ns,t_j_ns,state` per loop of the graph snapshot, state `active`,
`released` or `removed`; header only when there is none).

`--pace X` feeds each scan no earlier than its sensor time (since the first scan) divided by `X`
(`1` = real time); without it the replay runs as fast as it can. Use it to bench
`deterministic: false` (ADR-033): replayed faster than the sensors, the front-end outruns the
backend thread, scan-matches against a map many keyframes old and drifts. `bench.json` also
reports the backend-thread counters `n_backend_keyframes_dropped`, `n_backend_fixes_dropped`,
`n_backend_prunes_dropped`, `n_backend_updates_dropped`, `n_backend_corrections`, the map
snapshot counters `n_map_publish_skipped`, `n_map_full_copies`, the loop-thread counter
`n_loop_requests_dropped` and the loop latency `loop_latency_ms_mean` / `loop_latency_ms_max`
(from a keyframe reaching the backend to a loop of its search entering the graph).

`--map-out FILE.pcd` also writes the global map after the replay. The map is every keyframe
cloud in the keyframe store, placed at the backend's optimised pose at the end of the run, in
frame `w` and in metres. The file is binary PCD with `x y z` float32, which CloudCompare and
`pcl_viewer` open. `map_export.voxel_m` sets an optional centroid downsampling; the default 0
keeps every stored point, which the store already holds at `map.keyframe_voxel_m`. The point
count, export time and file size are printed. `est.tum` and `bench.json` do not change. Design
notes: ADR-016, amendment of 2026-10-29. Keyframes evicted by `map.max_keyframes` are not in the
map. The no-GTSAM build cannot export a map (exit 2).

Desktop with ROS 2 Jazzy (workspace contains this repo under `src/multi-sensor-slam`). colcon
stops at the root `CMakeLists.txt`, so name the four packages' paths (ADR-013, ADR-031):
`multi_sensor_slam` (root superbuild: core, tests, bench), `mss_core` (`core/`), `mss_ros2`
(`ros2_node/`, finds `mss_core` through colcon's prefix path) and `mss_teleop` (`mss_teleop/`,
the teleop launch, `sim/README.md` "Teleop").

```sh
pkgs="src/multi-sensor-slam src/multi-sensor-slam/core src/multi-sensor-slam/ros2_node src/multi-sensor-slam/mss_teleop"
colcon build --paths $pkgs --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
. install/setup.bash
ros2 launch mss_ros2 mss.launch.py   # config:=<file> overrides the config path
```

`mss_node` gets the path of `config/default.yaml` (installed to `share/mss_ros2/config`) as the
string parameter `config_path` (and an optional `config_overlay`) and logs `mss_node up; ...`
once. It subscribes to `/lidar/points` (bridged PointCloud2 with per-point `t` and `ring`),
`/imu/data`, `/gnss/fix` and `/wheel/odom`, and publishes `/mss/odometry`, `/mss/path`, TF
`map -> <frames.body>` (`imu_link`, the IMU) and `/mss/map` (the global map from `Estimator::export_map()`, 1 Hz,
transient local). Topics, frame names, QoS depths, timer periods and the GNSS ENU origin are
ROS parameters of the node; design and parameter list: ADR-024. With `viz.enabled:=true`
(default false, ADR-031) it also publishes the optimised graph (`/mss/graph/keyframes`,
`/mss/graph/loops`, `/mss/graph/path`, `/mss/graph/counts`), the world state `/mss/paused`, and
serves `/mss/save` and `/mss/pause`; `viz.rate_hz`, `viz.save_dir`, `viz.run_id`,
`viz.gz_world`, `viz.gz_timeout_ms`, `viz.paused_after_s` and `viz.running_min_rtf` are
declared only then.

Play a bridged bag (the noise bridge's `bag/`, e.g. from `tools/record_scenario.sh` or
`tools/run_integration.py`'s `data/bridged/bag`) into the node, with RViz:

```sh
ros2 launch mss_ros2 mss_bag.launch.py bag:=<run>/bag rviz:=true \
  overlay:=install/mss_ros2/share/mss_ros2/config/sim/warehouse.yaml \
  origin_lla:="21.0278 105.8342 12.0"   # the scenario's origin_lla; omit to use the first fix
```

Other arguments: `rate:=1.0`, `config_path:=<default.yaml>`, `body_frame:=` (empty: the
config's `frames.body`, `imu_link`, the parent of `lidar_link` in the sim bags' `/tf_static`),
`delay_s:=5.0` (the node must have subscribed before play starts: with 2 s a Gazebo bag lost
its first second on a loaded desktop), `exit_on_end:=true` (stop when the bag ends).

Live from Gazebo instead of a bag (desktop with Gazebo Harmonic; `PYTHONPATH` must hold the
`sim/` Python dependencies, see `sim/README.md` "Live"):

```sh
ros2 launch mss_ros2 mss_live.launch.py scenario:=sim/scenarios/E-01.yaml rviz:=true
```

It starts Gazebo paused with the raw sensor topics under `/sim/raw`, the online noise node
(`mss_sim.live_node`, the offline bridge's models), `mss_node` with the scenario's overlay and
ENU origin, and RViz, then unpauses once every consumer has subscribed. Arguments: `rtf:=1.0`
(real-time factor), `headless:=true` (`false` opens the Gazebo GUI), `render_engine:=ogre2`,
`seed:=` (default: the scenario's), `assets_dir:=` (default `results/live/<id>/assets`),
`config_path:=`, `overlay:=` (default: the scenario's `pipeline_config`), `body_frame:=`,
`exit_on_end:=true` (shut down at `duration_s` + 2 s of sim time; by default the world pauses
there and everything stays up).

Docker: `docker/Dockerfile` (usage in its header) builds the same three packages, runs the
superbuild and `mss_ros2` tests (`colcon test --packages-select multi_sensor_slam mss_ros2`),
and installs the bench at `/ws/install/multi_sensor_slam/bin/mss_bench`; the image's default
command runs the launch file. CI then runs the launch check, which passes when the launch is
still up after 15 s and the startup line was printed, and the bag and live launch files load
(`--show-args`) (`tools/ci/check_launch.sh [INSTALL_DIR]`
also works on any machine with ROS 2 Jazzy):

```sh
docker run --rm -v "$PWD:$PWD" -w "$PWD" mss bash tools/ci/check_launch.sh
```

## Python tooling

```sh
pip install -e ".[dev,eval]"
ruff check . && ruff format .
pytest
```

Simulation noise layer (offline, no ROS; details in `sim/README.md` and `docs/adr/011-simulation.md`):

```sh
PYTHONPATH=sim python -m mss_sim bridge <raw_bag> sim/scenarios/E-01.yaml results/<run-id>   # raw bag -> noisy bag + gt.tum
python tools/mutate_bag.py <in_bag> <out_bag> --drop 0.05 --reorder 0.02                     # E-03 bag: packet loss, reordering
PYTHONPATH=eval python -m mss_eval.noise_report <bag_dir> sim/noise/<profile>.yaml --out results/<run-id>/noise  # declared vs measured noise
```

Gazebo simulation (desktop only; worlds, robot template, driver, `tools/record_scenario.sh`): `sim/README.md`, section Gazebo.

### Integration tests (E-01..E-03, PF-01)

`tools/run_integration.py` synthesises a bag, runs the noise bridge and `bag_to_mssdata.py`
(E-03: `mutate_bag.py` first), replays each dataset through `mss_bench` and scores `est.tum`
against the ground truth with `mss_eval.ate`, then compares with `eval/baselines.json`.

The data are a synthetic box circle, not the warehouse lap: a circle of radius
R = V / W = 0.5 / 0.3 = 1.67 m (5 s still, 2 s speed ramp) inside a 16 x 10 x 4 m box, using the
seed, duration, origin, noise profile and `T_b_l` of `sim/scenarios/E-01.yaml` and
`config/sim/warehouse.yaml`. The scenario's `world` and `trajectory` are not used yet. The
synthetic-data values come from the scenario's `prep` block (a scenario without one is a setup
error, exit 2):

```yaml
prep:
  static_s: 5.0              # still phase for IMU initialisation
  ramp_s: 2.0                # speed ramp after the still phase
  speed_mps: 0.5             # cruise speed V
  omega_radps: 0.3           # yaw rate W; circle radius R = V / W
  box_half_m: [8.0, 5.0, 2.0]
  mutate:                    # E-03 only, optional: mutate_bag.mutate() arguments
    drop_fraction: 0.05
    reorder_fraction: 0.02
    window_ns: 20000000
    seed: 42
```

Every value must be a finite number > 0, except in `mutate`: the fractions lie in [0, 1] with
at least one > 0, and `seed` >= 0. Without `mutate` the harness can run E-01 and E-02 only;
asking for E-03 is then a setup error (exit 2). These parameters and
`prep_source` (the scenario path) are written to `integration.json` under `data_source`, so a
baseline recorded on this data is not silently compared with a different dataset later.

Gates: E-01 fails if ATE RMSE is more than 20 % above its baseline; E-02 needs a byte-identical,
non-empty `est.tum` on a second run; E-03 must not crash (bench exit 0 or 3), must show that the
drops reached the bench (fewer scans processed than the E-01 dataset holds), and must stay
within the E-01 threshold; PF-01 only warns when the per-scan p95 latency is 20 % above
baseline. A `null` baseline passes with a note that prints the measured value. Each bench run
is killed after `--timeout-s` (default 10 x the scenario duration), which fails that test. The
bench is any command, so it can run in Docker or WSL; all paths are passed absolute. A
`{container}` in `--bench-cmd` (as in `docker run --rm --name {container} ...`) becomes
`mss-bench-<run-id>-<test-id>`, and on a timeout the harness also runs `docker kill` on that
name so the container does not keep running after its client is killed. Locally on
Windows with the bench built in WSL:

```sh
PYTHONPATH="sim;eval" python tools/run_integration.py \
  --bench-cmd "wsl -- env LD_LIBRARY_PATH=/home/<user>/opt/gtsam/lib /home/<user>/mss-build/<build-dir>/bench/mss_bench" \
  --path-style wsl --out results/local-<date> --plots
```

(`;` is the Windows `PYTHONPATH` separator; from Git Bash also set `MSYS_NO_PATHCONV=1`.)
On Linux drop `--path-style wsl` and pass the bench path directly; `--tests E-01,E-02` and
`--duration-s S` select a subset or shorten the scenario. Outputs (only under `--out`):
`E-0x/` (bench outputs, `ate.json`, `traj_xy.png`), `integration.json`, `summary.md`, and the
regenerable bags and datasets in `data/`. Exit codes: 0 every gated check passes, 1 a gated
check fails, 2 setup error (missing scenario, baselines or bench command, data preparation
failure, unexpected exception). CI runs it in the `docker-full` job; the summary goes to the job's step summary and
the results to the `integration-<run-id>` artifact.

### Sensor impact explorer (ADR-032)

A local page for seeing how each sensor shapes the result. It re-runs the pipeline offline on one
clean recording. You can toggle the GNSS, wheel odometry and loop closure factors, scale the
simulated noise of each sensor and add timed faults: a GNSS outage or jump, a LiDAR blackout or
occlusion, an IMU bias step, spike or freeze, wheel slip. Then compare runs against ground truth
and each other.

LiDAR and IMU are the backbone and stay on. The noise multipliers change the simulated sensor
only: the overlay sigmas and the GNSS fix covariance stay at the unscaled profile, so the
estimator is not told that a sensor got worse. LiDAR range noise and IMU noise start at 1x,
because Gazebo already put that much into the recording. The bridge adds sigma * sqrt(k^2 - 1)
on top. GNSS and odometry noise come from the bridge alone, so they also go down to 0.

```bash
# 1. Install the extra into its own directory. The UI libraries pull in numpy 2, which breaks
#    the system scipy and matplotlib if installed into the user site.
pip install --target ~/mss-explorer-pydeps -c <(printf "numpy==1.26.4\npyarrow<20\n") \
  "streamlit>=1.39" "plotly>=5.24"
export PYTHONPATH=~/mss-explorer-pydeps:<sim deps>:$PWD/tools:$PWD/sim:$PWD/eval

# 2. Make one clean recording per scenario (Gazebo, a few minutes).
tools/record_scenario.sh sim/scenarios/ROOM-01.yaml results/explorer/recordings/ROOM-01/

# 3a. Run from the command line. The examples are a reference run, loops off, a GNSS outage
#     and a LiDAR blackout.
export MSS_BENCH_CMD="env LD_LIBRARY_PATH=<gtsam lib> <build>/bench/mss_bench"
python -m mss_explorer run tools/mss_explorer/examples/room01_gnss_outage.yaml
python -m mss_explorer list

# 3b. Or open the page at http://localhost:8501
python -m streamlit run tools/mss_explorer/app.py --global.developmentMode false \
  --server.address 127.0.0.1
```

The page shows:
- the top view of every run over ground truth, with the fault segments dashed, the loops (from
  the bench's `loops.csv`) drawn as links and a time cursor. Options: the world's boxes
  underneath (from `sim/worlds/<world>.sdf`), one run's map (the bench's `--map-out`, saved as
  `map.pcd` in the run directory, cut to 0.2-2.5 m height), each pose coloured by its position
  error on one scale for all runs, and an estimate-to-truth segment every 2 s;
- the position error over time, with the fault windows shaded and the time cursor. A click on a
  point of either chart moves the cursor to that point's time;
- ATE (online `est.tum` and optimised `kf_opt.tum`), RPE over 10 m and 50 m, and accepted loops;
- the ATE change of every run against a chosen reference run.

**Export report** writes `summary.md` with PNGs under `results/explorer/reports/`.

The four ROOM-01 examples, from one recording, have these results:

| run | ATE online [m] | ATE opt [m] | loops | ΔATE % (opt) |
|---|---|---|---|---|
| reference: loops on, GNSS off, 1x noise | 0.045 | 0.038 | 2 | 0 |
| no loop closure | 0.046 | 0.046 | 0 | +19.3 |
| GNSS on, outage 60-120 s | 0.053 | 0.043 | 2 | +13.7 |
| LiDAR blackout 100-105 s | 0.045 | 0.039 | 2 | +2.6 |

Each run took about 2 minutes. Indoors at 1x noise, GNSS (1 m sigma, multipath) makes the
estimate worse, not better. Its error during the outage (0.024 m mean) is half the error before
it (0.051 m). A 5 s LiDAR blackout is bridged by the IMU and wheel odometry.

![Position error over time of the four ROOM-01 runs, fault windows shaded](docs/media/explorer-room01-errors.png)

Runs are cached under `results/explorer/runs/<key>/`. The key hashes:
- the spec;
- the git commit, plus uncommitted edits under `config/`, `sim/`, `tools/` and `eval/`;
- the recording (`record_summary.json`);
- the bench command, with the size and time of every file it names.

Re-recording, editing a config or rebuilding the bench therefore starts new runs.

A run's status is one of:
- `ok`: finished and scored. Bench exit 3 (some records not processed) is noted in the reason.
- `lost`: fewer than 10 poses, or the estimate covers less than half the scenario (gaps over 1 s
  do not count). Shown as such, not as a number.
- `failed`: bench error exit, timeout, or no `est.tum`. Not cached: it runs again next time.
- `running`: in progress. The page shows a progress bar per run with its step (noise, faults,
  convert, bench, score) and the time so far, and marks that the table and plots hold finished
  runs only.

At most two runs execute at once.

## Configuration

All tunables live in `config/default.yaml` under `mss_node.ros__parameters` (ADR-008), one
section per module (`frames`, `imu`, `gnss`, `wheel_odom`, `lidar`, `preprocess`, `map`,
`scan_match`, `degeneracy`, `loop_closure`, `backend`, `realtime`); each key carries its unit in
the name or a comment. A scenario overlay (for example `config/sim/warehouse.yaml`) may only
override keys that exist in the default. `mss::pipeline::load_config(default, overlay)` merges
and validates both files at start-up and reports every bad key in one message
(`<dotted.key>: <reason>`): missing or unknown keys, wrong types, out-of-range values and
non-unit quaternions. Angles are given in degrees with a `_deg` suffix in YAML and loaded
into `_rad` fields in radians (angular rates use `_radps` keys and are already in rad/s);
quaternions are Hamilton `[w, x, y, z]` with a `_wxyz` suffix.

GNSS fusion keys: `gnss.align_min_pairs` (accepted fixes before the w->e alignment is used),
`gnss.align_min_spread_m` (minimum RMS horizontal spread of those fixes, m) and
`gnss.chi2_gate` (NIS threshold of the chi-square innovation gate, 3 DoF, default the 95 %
quantile 7.81), `gnss.max_consecutive_rejects` (fixes; after that many chi-square rejections in
a row the aligner restarts, so a front end that drifted during an outage can re-align).
`gnss.align_check_yaw_sigma` (ADR-025, default on since G13; false is the previous behaviour) makes the default aligner (`GnssAligner`)
also wait until its predicted yaw 1-sigma (from the declared fix covariance, floored at
`gnss.align_yaw_min_var_m2`) is at most `gnss.align_yaw_max_sigma_deg`; the sigma itself is
always computed (`docs/derivations/gnss.md` section 4.1).
`gnss.attach_prealign_fixes` (ADR-022, default off) keeps the fixes received before the first
alignment, the static ones of the IMU initialisation window included, in a buffer of
`gnss.prealign_max_fixes` fixes and adds them as factors on their nearest keyframes once
aligned, so the translation of the GNSS frame is tied to keyframe 0 by measurements.
`gnss.align_yaw_from_track` (ADR-023, default off) takes the yaw of the w->e alignment from the
direction of the GNSS track against the body heading instead of fitting front-end positions
(`docs/derivations/gnss.md` section 5). Its keys:

- `gnss.align_yaw_chunk_fixes`: fixes per chunk.
- `gnss.align_yaw_max_sigma_deg`, `gnss.align_yaw_min_track_m` and
  `gnss.align_yaw_min_coherence`: the alignment waits until the predicted yaw 1-sigma, the
  track length and the track coherence pass them. They replace `align_min_pairs` and
  `align_min_spread_m`.
- `gnss.align_yaw_max_turn_deg`: segments that turn more are not used.
- `gnss.align_yaw_min_var_m2`: floor on the declared fix variance.
- `gnss.align_yaw_min_wheel_travel_m`: below it a segment counts as stationary.
- `gnss.align_yaw_reverse_nsigma`: detects reverse motion when no wheel data exists. With
  wheel odometry the direction of travel comes from the sign of the wheel speed.
- Design 2b (ADR-023 amendment, `docs/derivations/gnss.md` section 5.1):
  `gnss.align_yaw_wheel_turns` gives turn-gated segments their direction from the wheel path
  (of the odometry frame `frames.T_b_o`), with `gnss.align_yaw_wheel_slip_frac` as its error;
  `gnss.align_yaw_min_track_wheel_m` (3 m) replaces the minimum track when every segment has
  wheel data, and a consistency window compares the GNSS track with the wheel travel
  (`gnss.align_yaw_wheel_restart_m`; mismatches in `Stats::n_gnss_wheel_mismatch`, which grows
  with an odometer that over-reads by 2x or more). The direction of travel is the odometry
  frame's x axis, and the turn gate sees turns hidden in a GNSS outage. The
  default yaw sigma is 6 deg (proposed; it drops the 10 deg first-factor target, pending the
  owner).
- Root-cause study of the residual limits (`docs/derivations/gnss.md` section 5.2): a run of up
  to `gnss.align_yaw_wheel_max_gap_fixes` (4) fixes without an odometer reading is bridged; a
  stationary segment is extended over up to `gnss.align_yaw_merge_max_chunks` (10) chunks, so a
  slow robot aligns; and with `gnss.align_yaw_frontend_travel` the front end decides stationarity,
  the travel sign without wheel data and the path of a turn, where the scan matcher's marginal
  information along the travel axis reaches `degeneracy.eig_threshold` (100). The tolerance
  envelope per noise source (GNSS drift, white sigma, missing readings, speed, skid) is a
  hardware requirement.
  Waiting for the alignment does not affect the local pose, only the ENU output.
- Hardening of design 2b (`docs/derivations/gnss.md` section 5.3):
  `Stats::n_gnss_frontend_wheel_disagree` counts the segments where the front end held the
  robot still while the wheels moved.
  `gnss.align_yaw_wheel_gap_periods` bounds the wheel travel the odometer interpolates across a
  wheel-sample gap (`Stats::n_wheel_gap_bounded` counts them).
  `gnss.align_yaw_drift_var_m2_per_s` (the receiver's coloured drift as a random-walk rate,
  m^2/s) enters the yaw sigma.
  `gnss.align_yaw_path_min_turn_deg` sends gentle turns to the path of the odometry frame.
- `gnss.align_yaw_sigma_frontend_cov` (off): `GnssAligner`'s yaw sigma also counts the
  front-end position covariance (`docs/derivations/gnss.md` section 4.1).

Wheel-odometry robustness (`docs/derivations/wheel_odom.md` section 7), each off by default:

- `wheel_odom.gate_enabled` (ADR-035): each wheel delta is checked against the LiDAR relative
  motion of the same keyframe pair (planar x, y, yaw, 3 DoF chi-square against
  `wheel_odom.gate_chi2`, 16.266); a delta that fails is not added (`Stats::n_odom_gated`).
  Not run when the LiDAR has a degenerate direction. Box world with 4 s of wheel slip at 2x
  speed: ATE 0.72 m off, 0.005 m on (0.005 m without slip).
- `gnss.align_yaw_wheel_at_fix_time` (`docs/derivations/gnss.md` section 5.4): the track-yaw
  aligner gets the wheel odometer at the fix time instead of at the last wheel sample. With a
  2 Hz wheel the reading error drops from 0.05 m to 0; `Stats::n_gnss_wheel_mismatch` and the
  yaw sigma at alignment do not change in the box world.
- `wheel_odom.auto_disable_mismatch_chunks` (ADR-036, 0 = never): after that many chunks in a
  row at which the track-yaw aligner (`gnss.align_yaw_from_track`) finds the GNSS track and the
  wheel travel in disagreement, the wheel is switched off for the rest of the run: no more wheel
  factors (`Stats::n_odom_dropped_disabled`), no wheel readings to the aligner, one warning,
  `Stats::n_wheel_auto_disabled`. Box world with a 2x odometer scale and 3 chunks: ATE 2.94 m
  off, 2.48 m on (max yaw error 108 deg -> 15 deg; GNSS aligns instead of never).

`gnss.enabled` is off in `config/default.yaml` until multipath and outage are evaluated; the
sim scenarios turn it on by overlay. `backend.gnss_frame_variable` (ADR-019, default on)
estimates `T_e_w` as one graph variable shared by all GNSS factors, with a prior from
`backend.gnss_frame_tilt_sigma_deg` (tight, keeps it 4-DoF), `backend.gnss_frame_yaw_sigma_deg`
and `backend.gnss_frame_pos_sigma_m` (loose). `imu.init_max_acc_std_mps2` must exceed the per-sample accelerometer noise
`acc_noise_density * sqrt(rate_hz)` by about 3x, or the static initialisation never passes.
`backend.static_gravity_factor` (PR 4d, ADR-020, default on) adds the gravity direction of
the static initialisation window as a factor on keyframe 0's pose and bias (tilt against
horizontal accelerometer bias, no magnitude); `backend.static_gravity_sigma_scale` (default 2,
> 0) multiplies the window's standard error of the mean. It anchors the tilt, and so the
end-point drift along a corridor axis the LiDAR cannot see to what the window measured (it
does not stop mid-run wander, and the straight 20 s corridor misses 3 sigma_DR: ADR-020)
(`docs/derivations/imu_only_observability.md` sections 9, 10 and 12). **Start stationary**: the
factor reads the init window as the body at rest. A start in motion that the initializer still
accepts is caught by the rest gate when it turns or the wheels move
(`imu.init_max_mean_gyro_radps`, `imu.init_max_wheel_speed_mps`, `imu.init_gravity_check_sigma`;
counted in `n_gravity_factor_gated`). A steady straight acceleration passes the gate; the factor
is then wrong but costs at most +2.2 % ATE in the tests, because the initializer's attitude
comes from the same window, and in a scene that does not observe the travel axis no
statistic can detect it (ADR-020): starting at rest stays a precondition. The innovation
chi-square check `backend.static_gravity_check_keyframes` (default 0 = off; > 0 runs it at
that keyframe against `backend.static_gravity_chi2_gate`, counters `n_gravity_factor_removed`
and `n_gravity_factor_unchecked`) was evaluated and ships off: at rest it removed the factor
in 6 of 15 GNSS-corridor runs, with statistics that overlap those of starts in motion.
`imu.init_level_start` (ADR-027, default off) takes the body as level during the init window:
roll and pitch start at 0 and the window's mean specific force minus gravity becomes the
initial accelerometer bias. Off, a horizontal bias `b` becomes a tilt `b / g` that a straight
run never corrects. On Gazebo the map then climbs `|b| / g` per metre (E-04: 0.3 to 0.96 m
end height error, about 0.03 m with the flag), and E-01's ATE is mostly vertical (0.035 to
0.095 m, 0.014 to 0.016 m with the flag) (`docs/derivations/vertical_drift_study.md`). It
assumes a level floor and a level IMU mount: a slope or mount tilt `theta` becomes the tilt
error instead. `imu.init_level_max_bias_mps2` (default 0.75 m/s^2, 2.5 sigma of the bias, > 0)
bounds the horizontal mean taken as bias: above it (a ramp or mount tilt over about 4.4 deg)
the initialisation falls back to the flag-off rule and logs a warning.

`backend.relative_factor` (default `decoupled`, ADR-021) selects the form of the LiDAR and
loop relative-pose factors: `decoupled` (translation and rotation residuals separate, exact
Jacobians), `between` (`gtsam::BetweenFactor<Pose3>`, whose Jacobian omits the `Jr^-1` of the
`Logmap`; the behaviour before ADR-021) or `se3_exact` (the same SE(3) residual with exact
Jacobians). All three read the scan matcher's covariance the same way to first order and
differ only at large residuals; for a free translation axis `decoupled` keeps the axis free at
any rotation, which is why it is the default. `between` and `se3_exact` remain selectable for
comparison (`docs/derivations/backend_factors.md` section 5); any other value is a config
error.

Plane-fit gates and map spacing (ADR-007 amendment), all evaluated and off by default (the
shipped behaviour is bit-identical to main): `scan_match.plane_min_eig_ratio` (`[0, 1)`)
rejects a neighbourhood with `lambda_min > ratio * lambda_mid` (two faces across an edge). It
improves E-01 on noise-free sim data (2.2 to 0.95 mm at 0.01), but the ratio compares range
noise with patch size: at 1 cm noise about half of the planar 5-NN patches are rejected at
0.01, and on the ov_plain replay 0.01 gives ATE 14.8 to 24.0 mm and scan p95 6.1 to 11.5 ms
(0.05: 14.5 mm, 5.5 ms). Its cut of the corridor-axis information (1.1 to 0.10 %) is a
conditioning statement, not an accuracy gain: the fused corridor ATE goes 1.8 to 5.2 m.
`scan_match.min_mid_eig_ratio` (`[0, 1)`) rejects `lambda_mid <= ratio * lambda_max` (lines,
thin strips); at 0.2 it removes the S-02 box-edge bias but breaks narrow corridors.
`map.min_point_dist_m` (m, `>= 0`) makes a new point replace the nearest stored point of its
voxel closer than this: a memory and speed option (0.1 m: about 30 % fewer map points).
Tables: `docs/derivations/map.md` and `docs/derivations/scan_match.md` section 3.

`deterministic: true` (the default) runs the estimator on one thread with a fixed seed so a
replay reproduces bit for bit. It also sets `backend.single_thread` (not a YAML key): the first
such backend `Graph` caps TBB at one thread for the rest of the process, so GTSAM's iSAM2
never runs on worker threads (ADR-018). The limit is process-wide and never released; a later
Graph with `single_thread: false` in the same process stays limited and logs a warning. On a
300-keyframe test graph, timed in separate processes per mode, single-thread `optimize()` was
faster (0.195 s against 0.262 s per run); the E-01 bench replay was within run-to-run noise,
with lower CPU use. With `deterministic: false` TBB keeps its default parallelism, and
`Estimator::start()` (called by `mss_bench` and `mss_node`) runs the keyframe backend (graph,
keyframe store, loop closure, GNSS fusion, map writer) on its own thread while the front-end stays
in `run_once()` (ADR-033). They talk through lock-free single-producer single-consumer queues; a
full queue refuses the message and counts it (`n_backend_*_dropped` in `Stats` and `bench.json`)
instead of blocking the front-end, and the backend's corrections reach the front-end at a scan
boundary. With `loop_closure.enabled` a third thread runs the loop search and verification
(candidates, Scan Context, ICP); the backend hands it each keyframe's search over a queue (two
searches in flight at most, then refused and counted in `n_loop_requests_dropped`), keeps PCM and
adds the verified loops at the next keyframe it handles. `flush()` and `stop()` let the backend
handle every queued message and every loop search in flight before they join the threads.
Such runs are not bit-reproducible; baselines and E-02 use `deterministic: true`.

## Before committing

`pre-commit install` once; it runs clang-format and ruff. CI additionally builds with
`-Werror` and runs the tests.
