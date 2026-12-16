# Robust fixed-map LiDAR localisation — `feature/localisation`

## 1. Objective and scope

Estimate the robot's planar pose `(x, y, yaw)` in the known 2.500 m × 2.500 m arena from `/scan` alone, then keep it reliable while moving among three other robots that occlude the walls. Wheel odometry, the IMU and simulator truth are never estimator inputs. Keep motion prediction separable so odometry or IMU could be added later, without implementing fusion now.

Out of scope: SLAM or map learning, changes to Jack's or Adam's navigation code, and using `/odom` as an estimator input.

## 2. Coordinate, sensor and configuration conventions

- The map origin is the arena centre. `arena.yaml` sets `forward_axis: y`, `forward_sign: +1`; the home wall is at `y = -1.25 m`.
- `sensors.yaml` is the single source for our `0.200 × 0.200 m` footprint and the LiDAR mounting `(0.020, 0, 0.144) m`, yaw `0°` (provisional; confirm with `lidar_viewer`). The simulator, `lidar_tf.py`, both launch files and the estimator read it.
- The nominal start is `(0, -1.15, +90°)`. `match.yaml` holds the estimator prior (`start`) and the return target (`end`), both resolved by `frames.match_pose()`.
- `robot_sim/config/ms200.yaml` is the realistic LiDAR profile; `ideal` is `sim_node`'s defaults.

## 3. Architecture and information boundaries

```
                 robot_sim (simulation only)                        localisation
 /cmd_vel ──► sim_node ── dynamics.py: our robot, opponents ──┐
                 │        lidar.py: raycast walls + opponents  │
                 ├── /scan ─────────────────────────────────────┼──► localisation_node ── tracking.py ── scan_matcher.py
                 ├── /odom (= truth for now; may drift later)   │        ├── /localisation/pose, /localisation/valid
                 └── /sim/ground_truth ── scoring only ─────────┘        └── /localisation/diagnostics (per scan)
                                                │                                    │
                     scripts/benchmark_localisation.py live ◄────────────────────────┘
                     scripts/benchmark_localisation.py offline: dynamics + lidar + tracking, no ROS graph
```

- The estimator knows the walls only. Opponent poses and `/sim/ground_truth` reach the browser and the benchmark, never the estimator or any robot node.
- `tracking.py` holds the node's per-scan logic (prior until the first valid match, then the last accepted pose), so the offline benchmark runs exactly the node's estimator.
- The offline benchmark uses truth for scoring and for an evaluation-only *observable* label (§ Benchmark methodology).

## 4. Verified repository and upstream integration status

- `origin/main` at `79d3d9e` is merged (`7643627`): upstream's Ctrl-C race fix (also applied to `scan_for_slam`, which only this branch has), firmware arming, `fast_sweep`, and the clean Docker build. The clean build removes `build/` and `install/` only, so `ws/log/` results are kept.
- Adam's open PRs #20 (`arena_localizer`, particle filter), #21 (run recorder) and #22 (`arena_sweep`) are **not** merged. #20 also edits `sim_node.py`, `index.html` and `sim.launch.py`, and makes `/odom` drift with `odom_noise`; scoring here already uses `/sim/ground_truth`, so that change would not corrupt our benchmarks, but the files will conflict.
- Known CI issue, not caused by this work: running the smoke test repeatedly in one long-lived container makes `sim_node` fail to start on about every second run, on the merge commit as well. CI uses a fresh container each time, where it passes.

## Milestone A — Fixed-map initialisation (complete)

Six ideal-simulation starts (nominal, ±0.20 m, +0.28 m, heading and inward offsets) recovered truth to below 1e-6 m and 1e-5° from the unchanged nominal prior, including at 0° LiDAR yaw. A simulator-only start override (`start_x_m`, `start_y_m`, `start_yaw_deg`) moves truth without touching the prior.

## Milestone B — Realistic snapshot LiDAR simulation (complete)

`lidar.py` has `ScanModel` and `apply_sensor_errors()`: blind sectors, Bernoulli dropout, Gaussian noise and range quantisation, from one `random.Random(lidar_seed)` per run.

| Parameter | `ideal` (default) | `ms200` | Status |
|---|---|---|---|
| `scan_beams` | 180 | 360 | measured |
| `scan_rate` (Hz) | 20 | 12.5 | measured |
| `scan_range_min` / `scan_range_max` (m) | 0.05 / 12.0 | 0.12 / 8.0 | measured |
| `scan_missing_return` | `range_max` | `zero` | measured |
| `scan_range_quantum_m` | 0 | 0.001 | firmware |
| `scan_noise_std_m` | 0 | 0.010 | provisional |
| `scan_dropout_prob` | 0 | 0.02 | provisional |
| `rate` (physics, Hz) | 20 | 100 | simulator only |

Stationary live baseline: `ms200`, three starts × seeds 1–3, 2128 estimates, 100% valid, position RMSE 1.5–1.7 mm, heading RMSE 0.044–0.050°.

## Waypoint acceptance — simulation (complete; hardware pending)

`ros2 run robot_control localisation_test` drives a waypoint route on `/localisation/pose` and `/localisation/valid` alone, guards with `/scan`, and latches every fault with continuous zero commands. `scripts/localisation_route_sim.sh` runs it with truth. Without opponents: ideal and `ms200` circuits COMPLETE 7/7 in about 163 s, stop errors 3.5–4.1 cm (the 4 cm arrival tolerance), localisation at the stops ≤ 0.7 mm. All eight injected faults aborted as expected. Braking and clearance values are provisional; the rear beyond ±100° is blind.

## Milestone C — Moving opponent simulation (complete)

- **C1 Footprint geometry and containment.** `collision.py` adds a separating-axis rectangle test, arena-bounds containment and footprint outlines; `motion_collides()` takes optional fixed bodies. Tests show the existing segment test misses coincident and contained bodies, which is why the SAT test is needed.
- **C2 Deterministic spawning.** `dynamics.py` places up to three 0.200 m opponents (by rule R5, not tied to our footprint) against the opposite, right and left walls, facing inwards, with seeded lateral offsets within the legal ±0.28 m span, resampling any spawn that is not clear. Each opponent has its own spawn and motion streams (`opponent-<purpose>-<seed>-<index>`), separate from the LiDAR generator, so adding opponents leaves earlier ones in place.
- **C3 Multi-body motion and collision.** Random, bounded, piecewise-constant body velocities (speed ≤ `opponent_max_speed_m_s`, turn rate ≤ `opponent_max_turn_deg_s`, held 0.5–2 s). Bodies move one at a time each step, our robot first, each swept so no corner moves more than 1 cm between checks, against the walls and every other body at its current pose. A blocked opponent stays put and draws a new movement next step. Touching is allowed; overlap is not. This guarantees no overlap between checks for bodies of this size, not physically simultaneous collision resolution.
- **C4 LiDAR occlusion and visualisation.** Scans raycast walls plus opponent outlines; the browser draws opponents as outlined squares and lists their poses.

`opponent_count=0` (default) passes no bodies and no extra segments, so behaviour is unchanged. Opponents need `world:=competition_arena`.

```bash
ros2 launch robot_bringup sim.launch.py world:=competition_arena lidar_profile:=ms200 \
    lidar_seed:=1 opponent_count:=3 opponent_seed:=1
# still opponents: opponent_max_speed_m_s:=0.0 opponent_max_turn_deg_s:=0.0
```

Tests (`test_collision.py`, `test_dynamics.py`): contact, grazing and containment cases; identical trajectories per seed; long 1.5 m/s runs checking bounds, walls and every pair after each step; 10 m/s head-on and 8 m/s crossing (0.4–0.5 m per step) without tunnelling; static opponents; occlusion by the nearest of two opponents; beams through gaps.

## Milestone D — Reproducible baseline evaluation (complete)

- **D1 Independent ground truth.** `sim_node` publishes `/sim/ground_truth` (`nav_msgs/Odometry`, map frame) each physics step. Truth, `/odom` and any scan taken in a step share one stamp and the pose is constant between steps, so the latest truth at or before a scan's stamp is exact. The simulator logs every refused move of our robot.
- **D2 Shared estimator behaviour.** `tracking.py` (`tracking_setup`, `localise_scan`) is the node's former logic, unchanged; a test checks equality with direct matching.
- **D3 Stamped diagnostics.** `/localisation/diagnostics` (`diagnostic_msgs/DiagnosticArray`) for every scan, stamped with it: validity, reason, candidate pose, RMS residual, inliers per wall, point count, iterations, processing time and scan age. Public topics are unchanged.
- **D4 Offline and live benchmarking.** `scripts/benchmark_localisation.py` (live, default) and `... offline` (§ Benchmark methodology).
- **D5 Measured baseline and failure analysis.** § Benchmark methodology and measured results.

## Comparative experiment — odometry-assisted localisation (pending)

Compare against PR #20's particle filter only with equal geometry (square 0.200 m footprint), the same LiDAR mounting from `sensors.yaml`, the same starts, trajectories, seeds and scans, and scoring against `/sim/ground_truth`. Its odometry noise must come from its own seeded stream. The PR's circular collision radius, `map -> odom` publisher, `/arena_pose` topic and browser port must be reconciled first.

## Decision gate — is estimator revision justified? (yes)

The baseline is far more precise than needed in benign conditions, but its **validity check accepts gross errors**. Measured with the unchanged estimator:

1. **Moving opponents capture the association.** In 60 s stationary trials at the start, 15 of 40 trials with three moving opponents and 5 of 40 with one produced gross false-valid estimates, up to 1.28 m. An opponent near our home wall presents faces parallel to it and within the 0.25 m gate, which become home-wall inliers; tracking from the shifted pose lets the estimate slide backwards through the wall while still "valid". Every such scan was observable at the true pose.
2. **Symmetric re-acquisition.** After 1.0 or 1.5 s without returns while turning at 1.5 rad/s, every trial locked onto the 90°-rotated pose and reported it valid. After 0.5 s every trial recovered correctly.
3. **No recovery after a long translation.** After 0.3–0.45 m of forward travel without returns, the estimate never became valid again (safe, but lost).
4. **Underconstrained views.** With only ±20° visible, valid estimates appeared when the sector crossed a corner after a long invalid period, all at the 90°-rotated pose.

No in-spec estimate was rejected in any scenario: validity is too permissive, not too strict. Milestone E is justified, starting with consistency checks rather than a new optimiser.

## Milestone E — Model-aware occlusion rejection (next)

- **E1 Predicted wall ranges.** For candidate `q`, raycast each used beam from the mounted LiDAR to the first wall, `r_wall(q, α)`, and classify returns as wall-consistent, short (possible foreground), long (inconsistent with `q`) or missing. Check footprint containment of `q`.
- **E2 Hybrid classification and refitting.** Gauss–Newton candidates as now, then refit on wall-consistent points only; never a universal near-range cutoff. Guard against "everything is occluded".
- **E3 Observability and uncertainty.** Validity from support on both wall directions and the information matrix; any covariance is approximate local uncertainty, not a calibrated posterior. A lost-state rule (time since last valid, motion since) so a stale prior cannot re-acquire a symmetric pose as valid.
- **E4 Held-out comparison.** Paired against the baseline on the same seeds, with new held-out seeds; targets in § Acceptance criteria.

Start with E1 and E3 as validation only, measured on the 60 s moving-opponent, blackout and underconstrained sets, before any refit.

## Milestone F — Continuous LiDAR-only tracking (later)

- **F1 Rolling acquisition and angular binning.** Simulate the MS200's 10 Hz rotation with 12.5 Hz publication and whole-degree truncation (≈0.5° expected bias).
- **F2 Motion prediction.** Constant velocity from the last two accepted poses, with timestamp-aware gates; keep prediction separate from fitting.
- **F3 Invalidity and local recovery.** Explicit stale state; local recovery only where continuity supports it, never global claims against the 90° symmetry.
- **F4 Optional de-skewing.**

The unused `tracking` and `imu_fusion` sections of `localisation.yaml` should become meaningful in E3/F2 or be removed.

## Milestone G — Physical validation (later)

- **G1 Read-only recording and isolated replay.** Review PR #21's recorder; it starts on a `/cmd_vel` publisher, which stationary dry runs deliberately lack, so it needs a start trigger that is not a motor command. Replay on an isolated domain, never 20, with `/cmd_vel` excluded.
- **G2 Mounting and noise calibration.** LiDAR offset and yaw, angle binning, wall-height margin (13 mm), noise and dropout.
- **G3 Stationary and controlled occlusion trials** with measured corner and centre positions and 20 cm objects.
- **G4 Hand-pushed trajectories.**

No physical motion without separate approval.

## Acceptance criteria

| Criterion | Target | Baseline (unchanged estimator) |
|---|---|---|
| Ideal simulation | no regression | 0 error, 100% valid |
| Initialisation | ≥ 95% in representative conditions | 100% (240/240) outside the underconstrained set |
| Accuracy when observable | position p95 < 3 cm, heading p95 < 3° | met in every pooled scenario except where gross errors dominate |
| Gross false-valid (> 10 cm or > 5°) | none in the underconstrained suite, none expected elsewhere | **fails**: underconstrained 51 scans; moving opponents 12–38% of 60 s trials; symmetric re-acquisition |
| Throughput | sustain 12.5 Hz; p95 < 40 ms on the Pi 5 (provisional) | laptop p95 7–10 ms tracking; Pi 5 not measured |
| Invalidation and recovery | reliable and bounded | 0.5 s outage: recovered; ≥ 1 s while moving: lost or wrong |
| Simulated bodies | no collisions or overlaps | none observed |
| Waypoint controller | latched aborts preserved | preserved |

Accuracy is always reported with valid coverage. Controller stopping error is reported separately from estimation error.

## Benchmark methodology and measured results

**Offline** (`benchmark_localisation.py offline`): 12 s trials (or `--duration`) of scripted body-frame motion — stationary; forward 0.3 m/s for 1.5 m; strafe 0.3 m/s left 0.6 m then right 1.2 m; rotate 1.5 rad/s for 600° — from the nominal start and from `(-0.28, -1.13, 95°)`. The prior is always nominal. Physics and scan rates follow each profile (100 Hz / 12.5 Hz for `ms200`). The LiDAR seed and opponent seed equal the trial seed, so scenarios with the same seed are paired. Truth is used only for scoring and to label a scan *observable*: at the true pose, at least 10 points within 0.10 m of a home or opposite wall and of a left or right wall. *False-invalid* means an observable scan was rejected although its candidate was in spec. Output goes to `ws/log/localisation_benchmark/<id>/` (`run.yaml`, `trials.csv`, `scans.csv`, `summary.md`); results are deterministic.

**Live**: `benchmark_localisation.py` scores every `/localisation/diagnostics` message against `/sim/ground_truth` and reports latency, scan age and skipped scans.

### Quick suite — 264 trials, 42,024 scans, revision `04daed5`

| Scenario | Valid | Init | Pos RMSE / p95 / max (mm) | Yaw RMSE / p95 / max (°) | Out of spec | Gross false valid |
|---|---|---|---|---|---|---|
| ideal | 100% | 24/24 | 0 / 0 / 0 | 0 / 0 / 0 | 0 | 0 |
| ms200 | 100% | 24/24 | 1.6 / 2.8 / 11.6 | 0.065 / 0.113 / 0.79 | 0 | 0 |
| noise 30 mm | 100% | 24/24 | 4.8 / 8.4 / 24.9 | 0.179 / 0.348 / 0.86 | 0 | 0 |
| dropout 30% | 100% | 24/24 | 1.9 / 3.3 / 14.5 | 0.077 / 0.136 / 1.10 | 0 | 0 |
| 1 static opponent | 100% | 24/24 | 5.9 / 9.4 / 11.7 | 0.145 / 0.347 / 0.79 | 0 | 0 |
| 3 static | 100% | 24/24 | 6.7 / 10.2 / 16.6 | 0.173 / 0.364 / 1.01 | 0 | 0 |
| 3 moving | 99.9% | 24/24 | 124 / 16.9 / 1280 | 0.208 / 0.428 / 2.08 | 52 | 67 (1 trial) |
| combined (30 mm, 10%, 3 moving) | 99.9% | 24/24 | 125 / 20.5 / 1286 | 0.310 / 0.623 / 2.93 | 60 | 74 (2 trials) |
| 3 static near walls | 100% | 24/24 | 9.0 / 13.9 / 40.2 | 0.217 / 0.429 / 1.20 | 15 | 0 |
| 1.5 s outage at 4 s | 73.8% | 24/24 | 440 / 1065 / 1068 | 38.6 / 90.0 / 90.8 | 0 | 491 (6 rotate trials) |
| underconstrained (±20° visible) | 2.1% | 0/24 | 856 / 1070 / 1073 | 73.2 / 90.4 / 90.7 | 0 | 51 |

Pooled RMSE is dominated by single gross trials where they occur; p95 and trial counts are the fairer summary.

### Targeted expansions

- **20 seeds, 12 s** (480 trials): `ms200` and one moving opponent, no gross errors; three moving, 1 of 160 trials gross, 6 out of spec.
- **60 s stationary** (80 trials): one moving opponent, 5/40 trials gross (max 0.60 m), 8/40 out of spec; three moving, 15/40 gross (max 1.28 m), 21/40 out of spec. Valid coverage stayed 99.4–99.9%: the estimator did not notice.
- **Noise and dropout** (24 trials each): position p95 1.4 / 4.2 / 8.4 mm at 5 / 15 / 30 mm noise; 2.9 / 3.3 mm at 10% / 30% dropout. All in spec.
- **Outage length** (24 trials each): 0.5 s, all recovered within 0.06 s; 1.0 s and 1.5 s, all six rotating trials re-acquired at 90° and all six forward trials never recovered.

### Live ROS runs (`ms200`, laptop, Ryzen 9 8940HX)

- Stationary with three moving opponents, 60 s × 3 seeds: seed 1 clean (RMSE 2.7 mm); seed 2 slid 1.29 m (281 gross scans); seed 3 had 12 gross scans (max 0.15 m). Opponent motion depends on timing live, so live runs are not reproducible scan for scan.
- Processing p50 4.3–4.9 ms, p95 6–10 ms, max 26–57 ms; scan age at receipt p50 ≈ 3 ms, p95 < 4.2 ms; no skipped scans.
- Waypoint circuit: one moving opponent COMPLETE 7/7 in 163 s; three moving (seeds 1–3) and three static ABORTED, latched, on "obstacle in the path" after 6–62 s; no refused moves, so no collisions; localisation 100% valid, max error 8–29 mm. Under heavy load from outside the container, two runs aborted on "localisation pose stale" (processing p50 60 ms, scan age up to 0.83 s): the controller reacted correctly.

### Processing cost (offline, one process)

Tracking p50 2.4 ms (ideal) and 3.9 ms (`ms200`), p95 3.8 and 7.0 ms, at most 15.5 ms in any scenario; first-scan initialisation with five seeds 15–36 ms p50, at most 46 ms (81 ms in an earlier run of the same trials). `_closest_wall` takes about 85% of estimator time, because every iteration re-linearises all points for scoring and backtracking. Pi 5 figures are still needed.

## Known limitations and open decisions

- Snapshot scans only; no rotation during a sweep, angle truncation or chassis occlusion.
- Opponents are taller than the LiDAR plane by assumption; real robots may be lower.
- Opponents move one at a time per step, swept at 1 cm; they never push each other.
- Live opponent runs are not deterministic; offline trials are.
- The near-wall placements and outage windows are single configurations, not sweeps.
- Open: whether E's first step is validation only or validation plus refit; the lost-state rule and its time and distance limits; whether to keep or remove the unused `tracking` and `imu_fusion` settings; how to reconcile PR #20's interfaces before the comparative experiment.
