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
                 ├── /scan ─────────────────────────────────────┼──► localisation_node ── tracking.py ── scan_matcher.py, validation.py
                 ├── /odom (= truth for now; may drift later)   │        ├── /localisation/pose, /localisation/valid
                 └── /sim/ground_truth ── scoring only ─────────┘        └── /localisation/diagnostics (per scan)
                                                │                                    │
                     scripts/benchmark_localisation.py live ◄────────────────────────┘
                     scripts/benchmark_localisation.py offline: dynamics + lidar + tracking, no ROS graph
```

- The estimator knows the walls only. Opponent poses and `/sim/ground_truth` reach the browser and the benchmark, never the estimator or any robot node.
- `tracking.py` holds the node's per-scan logic: match from the prior until the first acceptance, then from the last accepted pose; check the candidate (`validation.py`); store it only if accepted. The offline benchmark runs exactly this, with a chosen subset of checks for ablations.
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

No in-spec estimate was rejected in any scenario: validity is too permissive, not too strict. Milestone E was approved as validation only: no refit, prediction or fusion.

## Milestone E — Model-aware pose validation (complete)

The Gauss–Newton matcher is unchanged. Each candidate it returns is checked, never moved, and accepted only if every check passes (`validation.py`, `tracking.assess`); a rejected candidate never becomes the stored pose. The checks were added in this order, which defines the ablations:

- **E1 Physical feasibility.** The rotated footprint must lie inside the arena, within 0.03 m; contact at the nominal start is legal.
- **E2 Predicted-range verification.** For each usable beam, the range from the mounted LiDAR (translation and yaw) to the first wall at the candidate is predicted and compared with the measurement. Tolerance `(0.05 m + 0.02 × range) / cos(incidence)`, incidence capped at 80°. Returns are *wall-consistent*, *short* (possible foreground: never forced onto a wall), *long* (contradicts the candidate) or *missing* (neutral). Accept only with at least 30 and at least 50% of measured returns consistent, and at most max(5, 5%) long, so an isolated long return does not invalidate a pose.
- **E3 Observability.** Information matrix from the wall-consistent returns with the existing point-to-wall Jacobian, yaw scaled by 1 m per radian. Accept only with two non-parallel walls of at least 10 consistent returns each and a smallest eigenvalue of at least 5. Approximate 1-sigma (assuming 0.01 m range noise) are reported in the diagnostics; they are not a calibrated posterior, and the published covariance is unchanged.
- **E4 Continuity and lost state.** Before the first acceptance the candidate must lie in the `match.yaml` start region (3 sigma of `initial_pose_sigma`, lateral within the legal span). After it, translation and heading change since the last accepted pose must be within `1.0 m/s` and `240°/s` times the gap, plus 0.05 m and 5°. Once `240°/s × gap + 5°` reaches 45°, half the arena's 90° symmetry, or the gap exceeds `lost_after_s` (0.5 s), a rotated pose can no longer be ruled out: the estimator is **lost** and stays invalid. There is no global recovery. At 240°/s this happens after 0.167 s, so one missed scan is tolerated and two are not.

The bounds are provisional: 1 m/s and 4 rad/s are `fast_sweep`'s limits. Diagnostics now carry each check's result, the return counts, the smallest information eigenvalue, the approximate sigmas, the gap and jumps, and whether the estimator is lost; `valid` is the final decision and `matcher_valid` the matcher's.

**Method.** Failures were characterised first from the saved baseline. Every moving-opponent gross scan lay outside the arena along the robot's forward axis; every scan-loss and ±20° gross scan was a 90° symmetric lock. Thresholds were developed on development seeds only (quick seeds 1–3, 60 s seeds 1–10). There, good and gross candidates separate cleanly: consistent fraction p1 0.63 against p50 0.13, at most 6 long returns against a median of 111, and smallest eigenvalue p1 12.8 against p95 6.1. The eigenvalue threshold moved from 10 to 5 to stop rejecting accurate candidates. Evaluation used untouched seeds: quick 31–33, 60 s 101–120, targeted 41–43. E0 reproduces the `04daed5` baseline trial for trial.

### Held-out results, revision `bd54156` (784 trials)

| Set | Config | Valid | Accurate valid | Pos RMSE / p95 mm | Yaw RMSE / p95 ° | Gross scans | Trials with gross | False invalid | Recovered outages |
|---|---|---|---|---|---|---|---|---|---|
| Quick suite (264 trials) | E0 | 89.2% | 87.5% | 121 / 11.8 | 10.5 / 0.46 | 588 | 14 | 2 | 12/24 |
| | E1 | 89.1% | 87.6% | 120 / 11.4 | 10.5 / 0.45 | 511 | 12 | 2 | 12/24 |
| | E2 | 89.0% | 87.6% | 120 / 11.4 | 10.5 / 0.45 | 510 | 12 | 12 | 12/24 |
| | E3 | 88.9% | 87.5% | 118 / 11.4 | 10.3 / 0.44 | 492 | 6 | 46 | 12/24 |
| | **E4** | 83.5% | 83.4% | 5.3 / 10.1 | 0.18 / 0.38 | **0** | **0** | 1700 | 0/24 |
| 60 s, moving opponents, still at the start or mid-arena (160 trials) | E0 | 99.8% | 98.0% | 50 / 12.3 | 0.17 / 0.36 | 1250 | 22 | 3 | – |
| | E1 | 99.1% | 98.8% | 5.1 / 9.8 | 0.16 / 0.33 | 3 | 1 | 11 | – |
| | E2 | 99.0% | 98.8% | 5.1 / 9.8 | 0.16 / 0.33 | 3 | 1 | 59 | – |
| | E3 | 99.0% | 98.7% | 5.0 / 9.8 | 0.16 / 0.33 | 0 | 0 | 90 | – |
| | **E4** | 83.2% | 83.1% | 4.1 / 8.1 | 0.15 / 0.29 | **0** | **0** | 18138 | – |
| Targeted: outages 0.1–1.5 s, rotation at 0.5–3 rad/s, translation, near-wall, ±20°, parallel walls only, combined (360 trials) | E0 | 77.0% | 70.5% | 324 / 1064 | 33.8 / 90.0 | 3482 | 70 | 4 | 132/180 |
| | E1 | 76.9% | 70.5% | 324 / 1064 | 33.8 / 90.0 | 3470 | 70 | 4 | 132/180 |
| | E2 | 76.9% | 70.6% | 318 / 1064 | 32.2 / 90.0 | 3410 | 59 | 5 | 132/180 |
| | E3 | 76.1% | 70.2% | 312 / 1063 | 31.7 / 90.0 | 3206 | 36 | 123 | 132/180 |
| | **E4** | 46.9% | 46.9% | 5.6 / 11.8 | 0.17 / 0.36 | **0** | **0** | 8873 | 0/180 |

*Accurate valid* is in-spec valid scans over all scans, so rejecting more cannot raise it. *False invalid* counts rejected observable scans whose candidate was in spec; with E4 most are scans after the estimator became lost, when a stationary robot's candidate is still accurate. E0's "recovered" outages include trials where it later locked onto a rotated pose.

The same picture holds on the repeated original seeds: quick suite 683 gross scans in 15 trials for E0, none for E4; 60 s moving opponents (seeds 1–20) 1234 gross scans in 20 of 80 trials for E0, none for E1–E4, at 98.6% (E1–E3) and 86.6% (E4) valid.

**What rejects what** (checks evaluated in shadow on E0's own trajectory; episode onsets are the fair comparison, because after E0 accepts a wrong pose, continuity compares with that wrong pose): every moving-opponent onset at the start fails feasibility and range consistency, and most fail observability (moving1 8/8/6, moving3 33/33/28 onsets, seeds 1–20); the mid-arena moving-opponent failure (3 scans, 1 trial) passes E1 and E2 and is caught by observability; every ±20° onset (11/11) and parallel-wall onset (65/65) fails observability; symmetric locks after scan loss pass E1–E3 and only continuity rejects them, after which the estimator is lost.

**Availability per scenario, E4, held out.** Ideal, `ms200`, 30 mm noise, 30% dropout, one and three still opponents, near-wall opponents: 100%. Combined (12 s): 88–99%. One moving opponent, 60 s: 92.8% still at the start, 97.1% mid-arena. Three moving, 60 s: 65.0% at the start, 78.0% mid-arena. Any outage of two or more scans (0.1 s and longer): lost for the rest of the trial, 0 of 180 recovered. ±20° and parallel-only: invalid, as intended.

**Sensitivity to the turn-rate bound** (E4, held out). At 90°/s instead of 240°/s: targeted 53.4% valid with 60/180 outages recovered (0.1 s and 0.25 s), 60 s moving 86.6%, still no gross scans. 90°/s is below what `fast_sweep` commands, so it is not a safe default; the absence of errors there is not proof of safety.

**Live ROS** (`ms200`, laptop, quiet machine). Ideal and `ms200` circuits COMPLETE 7/7 with no collisions and unchanged accuracy (`ms200` RMSE 2.0 mm). With three moving opponents (seeds 1–3) and one (seed 4), every route ended in a latched "obstacle in the path" abort, with no collisions and no false-valid scans. Stationary for 60 s with three moving opponents: seed 1 fully valid; seeds 2 and 3 became lost after about 2 s and 6 s and stayed invalid (3.8% and 9.8% valid). Before validation, seed 2 slid 1.29 m. Truth pairing: ideal scans 3284/3284 at the identical truth stamp; `ms200` scans pair with truth held at most 2.2 ms, exact because the pose is constant between steps.

**Cost** (single process, laptop). The checks add 1.1 ms p50 and 1.6 ms p95 per scan. Tracking totals 5.3 ms p50, 9.3 ms p95, 19.7 ms max; first-scan initialisation 37 ms p50, 53 ms max. That is well within the 80 ms scan period, so `_closest_wall` was not optimised. Pi 5 not measured.

### Conclusion

Validation alone achieves the reliability target: no gross false-valid estimate in 784 held-out trials, or on the repeated original seeds and live runs, with nominal accuracy unchanged. It does not achieve availability. E1–E3 already remove every moving-opponent failure at about 99% availability, but only the lost rule stops symmetric re-acquisition after scan loss, and because rotation cannot be bounded without a rotation measurement, the rule makes the estimator permanently lost after two consecutive rejections. Three moving opponents then cut availability to 65–78% over 60 s, and any outage of two or more scans ends localisation for the match.

So hybrid refitting and continuous tracking are justified, for availability rather than safety:

1. **Bounded rotation during gaps** is the larger gain. A gyro (the board's ICM42670P) would let continuity tolerate longer gaps safely. This needs separate approval, because fusion has been out of scope.
2. **Hybrid refitting** on wall-consistent returns would make fewer rejections when opponents are close, and so fewer transitions to lost.
3. **Local recovery** from lost is possible only where continuity or another measurement bounds the heading. The square's symmetry rules out LiDAR-only global recovery.

## Milestone F — Continuous LiDAR-only tracking (later)

- **F1 Rolling acquisition and angular binning.** Simulate the MS200's 10 Hz rotation with 12.5 Hz publication and whole-degree truncation (≈0.5° expected bias).
- **F2 Motion prediction.** Constant velocity from the last two accepted poses, with timestamp-aware gates; keep prediction separate from fitting.
- **F3 Invalidity and local recovery.** Explicit stale state; local recovery only where continuity supports it, never global claims against the 90° symmetry.
- **F4 Optional de-skewing.**

`tracking` settings are now used by E4; the unused `imu_fusion` section was removed.

## Milestone G — Physical validation (later)

- **G1 Read-only recording and isolated replay.** Review PR #21's recorder; it starts on a `/cmd_vel` publisher, which stationary dry runs deliberately lack, so it needs a start trigger that is not a motor command. Replay on an isolated domain, never 20, with `/cmd_vel` excluded.
- **G2 Mounting and noise calibration.** LiDAR offset and yaw, angle binning, wall-height margin (13 mm), noise and dropout.
- **G3 Stationary and controlled occlusion trials** with measured corner and centre positions and 20 cm objects.
- **G4 Hand-pushed trajectories.**

No physical motion without separate approval.

## Acceptance criteria

| Criterion | Target | Baseline (E0) | Validated (E4) |
|---|---|---|---|
| Ideal and nominal `ms200` | no regression | 0 error; RMSE 1.6 mm | identical |
| Initialisation | ≥ 95% in representative conditions | 100% outside the underconstrained set | 100% (unchanged) |
| Accuracy of accepted estimates | position p95 < 3 cm, heading p95 < 3° | met except where gross errors dominate | **met** everywhere: p95 ≤ 11.8 mm, ≤ 0.38° |
| Gross false-valid (> 10 cm or > 5°) | zero in the targeted suite | fails: 5%, 14% and 19% of trials in the three held-out sets | **zero** in 784 held-out trials |
| Availability with sufficient wall visibility | ≥ 95% | 98–100% | **met** without moving opponents (100%); **fails** with them: 65–97% over 60 s, 88% over 12 s with three |
| Underconstrained and ambiguous scans | rejected | accepted at 90° | **rejected** |
| Stale estimates | never reused as fresh | not reused | not reused; rejected candidates never stored |
| Recovery after outage | bounded | wrong after ≥ 1 s while turning | **none**: lost after two missed scans |
| Throughput | sustain 12.5 Hz; p95 < 40 ms on the Pi 5 | laptop p95 9.3 ms | laptop p95 9.3 ms (+1.6 ms for checks); Pi 5 not measured |
| Simulated bodies | no collisions or overlaps | none | none |
| Waypoint controller | latched aborts preserved | preserved | preserved |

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
- Validation thresholds and motion bounds are provisional and tuned in simulation; the range tolerance assumes the provisional 10 mm noise and a ±5 cm wall-length tolerance.
- The lost state is permanent within a run; nothing restarts localisation except restarting the node.
- E0's continuity attribution is evaluated along E0's trajectory, so only episode onsets compare fairly.
- Open: approval for gyro-bounded continuity (fusion), and whether to start hybrid refitting first; the turn-rate bound to use when the active controller is slower than `fast_sweep`; how to reconcile PR #20's interfaces before the comparative experiment.
