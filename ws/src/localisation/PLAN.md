# Fixed-map localisation plan — `feature/localisation`

## Objective

Estimate the robot's global planar pose `(x, y, yaw)` in the known 2.500 m × 2.500 m Unibots arena from `/scan`, without using simulated ground truth or wheel odometry as an estimator input. Start with stationary initialisation; then maintain reliable estimates while moving in the presence of three other robots that occlude the arena walls. Keep the design open to future odometry/IMU prediction without implementing fusion now.

## Current conventions and status

- The map origin is the arena centre. `arena.yaml` sets `forward_axis: y` and `forward_sign: +1`; the home wall is at `y = -1.25 m`, with forward into the arena along `+y`.
- `sensors.yaml` sets our footprint to `0.200 × 0.200 m`. Its LiDAR mounting relative to `base_footprint` is `(0.020, 0, 0.144) m` and yaw `0°`, following upstream `main`'s forward-facing mount (provisional position; yaw still to be confirmed on hardware with `lidar_viewer`). The simulator, `lidar_tf.py`, both launch files and localisation preprocessing all read this one file.
- Our current nominal start is `(0, -1.15, +90°)` in map coordinates: centred at the home wall, rear edge touching. `match.yaml` holds separate `start` (estimator prior) and `end` (return-home target) offsets relative to this nominal pose; `frames.match_pose()` resolves both, and both are currently `(0, -1.15, +90°)`. The node exposes the target as `home_target`; nothing navigates to it yet.
- `frames.py` supplies the fixed walls. `scan_matcher.py` performs robust point-to-wall optimisation; `localisation_node.py` subscribes to `/scan` and publishes `/localisation/pose` and `/localisation/valid`. It does **not** subscribe to `/odom`, fuse an IMU, or publish `map -> odom`.
- Square-footprint collision checking and a LiDAR raycaster with the shared mounting are implemented in `robot_sim`.
- The simulator has two LiDAR profiles (Milestone B): `ideal`, the unchanged default, and `ms200`, which approximates our board's `/scan`. Physics and scan rates are independent.
- Upstream `main` (own strafing firmware, `lidar_viewer`) is merged.
- Milestone A is complete: six ideal-simulation start-pose benchmarks (nominal, ±0.20 m, +0.28 m, two heading/inward offsets) recovered truth to below 1e-6 m and 1e-5° from the unchanged nominal prior. Rerun at 0° LiDAR yaw for nominal, +0.20 m and the combined offset with the same result. These scans are noise-free; noise, dropouts, occlusions and moving opponents remain untested.
- Earlier checks: 40 passing localisation tests; a live stationary 20 Hz run returned 160/160 valid estimates and zero error against `/odom` at the nominal start. This verifies wiring and geometry, **not** convergence from an unknown pose. `/odom` currently equals simulator truth.

## Key design choices

1. **Known map, not SLAM.** Arena wall positions remain fixed; only the robot pose is estimated. Do not give the optimiser dynamic robot locations or simulator truth.
2. **Prior versus truth.** Initialise the estimator from the configured home-wall assumption, not the simulator's actual overridden starting pose. Later connect `match.yaml` to the prior while keeping test truth independently configurable.
3. **Walls provide geometric evidence.** For candidate pose `q`, a beam has predicted wall range `r_wall(q, beam)`. An observed range much shorter than this is *potentially occluded*; it should not be forced onto a wall. A return significantly longer than the predicted wall range is inconsistent with the candidate map pose, except for measurement error, missed returns or wall-model errors. Use tolerances and distinguish missing returns from measured ones.
4. **Never filter by a universal near-range cutoff.** True walls can be close when the robot drives near them; classify relative to predicted wall distance. Require enough geometrically independent wall support to avoid an 'everything is occluded' solution.
5. **Pure geometry separated from ROS.** Preserve the standalone matcher and LiDAR/raycast functions. ROS nodes orchestrate messages; benchmarking reads ground truth only on a separate evaluation path.
6. **Frequency is measured.** The board publishes `/scan` at about 12.5 Hz (80 ms); the ideal simulator profile uses 20 Hz. Match each new scan if processing can keep up, and measure calculation latency, scan age and dropped/stale messages under motion. Avoid accumulating a backlog of outdated scans.
7. **No IMU fusion in this phase.** Keep motion prediction logically separate from scan measurement updates, so a future odometry/IMU predictor can be inserted without rewriting the matcher. Do not introduce unused prediction-framework scaffolding.

## Milestone A — Reproducible unknown-pose evaluation (done)

Make **four immediate code changes**:

1. `ws/src/robot_sim/robot_sim/sim_node.py`: support an optional, explicit simulator-only starting-pose override (map `x`, `y`, yaw in degrees). If omitted, retain `world['start']` from the current config-derived nominal pose. Validate finite values and reject a starting footprint penetrating walls; ensure no truth is passed to the estimator.
2. `ws/src/robot_bringup/launch/sim.launch.py`: expose/forward the override to the simulator without breaking other worlds, drive options, TF publishers or the normal launch path. Use unambiguous units and an omitted/default setting that truly means 'use world start'.
3. `ws/src/robot_sim/test/test_sim_motion.py`: test the default, lateral overrides, valid offset/heading cases away from walls, invalid configurations and collisions at the start. Test whichever start-pose parsing helper is added, independently of ROS where feasible.
4. `scripts/benchmark_localisation.py` (new): a standalone, bounded ROS 2 evaluation tool. Subscribe to `/localisation/pose`, `/localisation/valid` and simulator `/odom`, associate samples by timestamp or a documented tolerance, compute position and wrapped-yaw errors, and output a clear per-run summary plus optional CSV. **Never** publish odometry to, or otherwise feed ground truth into, the localisation node. It should work against separately started simulator and localisation processes; no automatic spawning of conflicting simulator instances in this first version.

Acceptance: leave the localisation prior unchanged when overriding simulator truth; run several valid starts within the ±0.28 m lateral range and some inward/heading offsets; measure initial convergence and all-scan errors. Include a control trial where the initial guess differs from actual truth. Check the simulator remains usable on port 8080 and unrelated worlds still work.

## Corrected assumptions

- **Scan overlap.** The MS200 turns at 10 Hz and the board copies its 360-bin buffer every 80 ms, so with uniform rotation about 20% of bins are unchanged between consecutive scans. Consecutive scans are therefore not fully independent.
- **Rolling bins.** Each published scan mixes returns from up to one rotation (about 100 ms), stamped at publication time. Milestone B simulates snapshot scans only; rolling-scan simulation is a separate later step, independent of any optimiser change.
- **Angle binning.** The firmware truncates each return's angle to a whole degree (`firmware/main/ms200.c`), which probably adds a constant heading offset of about 0.5° and some angular jitter. To be confirmed on the hardware.
- **Wall height.** The LiDAR is at 0.144 m and the walls are 0.157 m high, so a small tilt can lose far-wall returns. Missing returns must stay neutral evidence.
- **Predicted ranges.** Inside the convex arena the predicted wall range along a beam is continuous in pose; its derivatives are discontinuous where the intersected wall changes.
- **Symmetry.** The fourfold rotational ambiguity of the square arena is fundamental, so the global pose must come from the home-wall prior and continuity. Reflections do not in general reproduce the same ordered scan.
- **Uncertainty.** A covariance from the inverse information matrix is an approximate local uncertainty, not a calibrated posterior.
- **Cost.** Predicted per-scan costs are hypotheses until measured on the Pi 5.

## Milestone B — Realistic LiDAR simulation (done)

`robot_sim/lidar.py` has a pure `ScanModel` (validated configuration) and `apply_sensor_errors()`: blind sectors, Bernoulli dropout, Gaussian range noise and range quantisation, in that order. A true range at or beyond `range_max`, or a noisy one pushed there, is a missing return; a range below `range_min` is published as measured. Nothing is clamped into the valid interval. One `random.Random(lidar_seed)` lives for the whole run and draws a dropout and a noise value for every beam, so each error keeps its own sequence. `sim_node` runs physics at `rate` and publishes scans at `scan_rate`; at equal rates the scan still follows each physics step, as before.

| Parameter | `ideal` (default) | `ms200` | Status |
|---|---|---|---|
| `scan_beams` | 180 | 360 | measured |
| `scan_rate` (Hz) | 20 | 12.5 | measured |
| `scan_range_min` / `scan_range_max` (m) | 0.05 / 12.0 | 0.12 / 8.0 | measured |
| `scan_missing_return` | `range_max` | `zero` | measured |
| `scan_range_quantum_m` | 0 | 0.001 | firmware |
| `scan_noise_std_m` | 0 | 0.010 | provisional |
| `scan_dropout_prob` | 0 | 0.02 | provisional |
| `scan_blind_sectors_deg` | none | none | not measured |
| `rate` (physics, Hz) | 20 | 100 | simulator only |

The profile is `robot_sim/config/ms200.yaml`; the mounting stays only in `sensors.yaml`.

```bash
ros2 launch robot_bringup sim.launch.py world:=competition_arena
ros2 launch robot_bringup sim.launch.py world:=competition_arena lidar_profile:=ms200 lidar_seed:=1
```

Baseline, existing optimiser unchanged, stationary, 20 s per run; the prior always stays at the nominal start. Starts are nominal `(0, -1.15, 90°)`, lateral +0.28 m `(-0.28, -1.15, 90°)` and combined `(-0.28, -1.13, 95°)`. Measured `/scan`: ideal 180 beams at 20.0 Hz; `ms200` 360 beams at 12.50 Hz (79.4–80.5 ms), 0.12–8.0 m, 2.0–2.1% zeros.

| Profile | Runs | Estimates | Valid | Position RMSE | Position p95 | Position max | Heading RMSE | Heading p95 | Heading max |
|---|---|---|---|---|---|---|---|---|---|
| `ideal` | 3 starts | 1132 | 100% | 0 | 0 | 0 | 0 | 0 | 0 |
| `ms200` | 3 starts × seeds 1–3 | 2128 | 100% | 1.5–1.7 mm | 2.7–3.1 mm | 4.4 mm | 0.044–0.050° | 0.087–0.096° | 0.20° |

First valid estimates arrived 0.9–1.3 s after the benchmark started, mostly node start-up. The CI smoke test's intermittent `sweep_planner` failure on Ctrl-C (exit 1, rclpy `RCLError: context is not valid` from inside `spin()`) predates this work: repeating the smoke test's start, 8 s, Ctrl-C sequence 25 times in isolated containers failed 3 times at `f44a891` and 4 times with these changes, always with that error. `sweep_planner` is unchanged. These are optimistic: independent noise with no occlusion, bias, angle binning or motion. They are the reference for later milestones, not evidence of hardware accuracy.

## Milestone C — Three moving robot occluders in simulation

Next after Milestone B.

- Model exactly three additional bodies, each a rotating 0.200 × 0.200 m square. They are **dynamic simulator obstacles**, not extra localisation landmarks and not independent ROS robots unless a later test requires that.
- Use deterministic random seeds, bounded speeds and turn rates, and collision-checked motion against arena walls, our robot and each other. On blocked moves, turn/choose a new velocity instead of tunnelling through geometry. Maintain reproducible initial placements with no overlaps.
- At every scan, raycast against the fixed walls **and** the current other-robot outline segments. Keep the known map in the estimator wall-only; other robots are unmodelled occluders from its point of view.
- Show all squares in the existing simulator browser, visibly distinguished from our robot. Report their positions in browser/debug ground truth only, not as localisation inputs.
- Make the robot count and seed configurable, with `count=0` preserving the current baseline. Tests cover motion bounds, collision avoidance, ray occlusion and reproducibility.

Likely files in this later milestone: `robot_sim/robot_sim/sim_node.py`, `robot_sim/robot_sim/lidar.py` and/or a small plain-Python dynamics helper, `robot_sim/robot_sim/web/index.html`, with associated simulator tests. Implement after Milestone B, so failures are attributable.

## Milestone D — Baseline occlusion and noise benchmark

Run the existing matcher across noise, dropout and opponent conditions with several seeds before changing it (see Milestone E). Make `scripts/` available in the simulator container.

## Milestone E — Model-aware occlusion handling

- Start only from the Milestone D baseline with the existing point-to-wall solver.
- Compare it with a wall-raycast observation model using `r_wall(q, alpha)` for each beam. For a return close to predicted wall range, use robust wall agreement; for a shorter return, treat it as potential occlusion and downweight/reject; for a longer return, diagnose inconsistency rather than treating it as a valid wall hit.
- Do **not** minimise a one-sided cost that is zero whenever all beams are classified as occluded: require minimum inlier counts, nonparallel wall support, informative angular coverage and a reasonable prior/jump gate. Return `valid=false` when the pose is underconstrained.
- Consider a hybrid method: use existing point-to-wall matching to generate candidates, then score/verify them with the predicted-range model. Benchmark computational cost before replacing the existing optimiser.
- Add tests for robots obscuring the opposite wall, two adjacent walls, near-wall operation, missing returns, spurious long ranges, noise and erroneous candidate poses.

Acceptance: no false-confidence estimate when too few walls remain observable; maintain good pose accuracy where independent walls are visible; measure the speed/robustness trade-off at the board's 12.5 Hz scan rate.

## Milestone F — Fast, continuous LiDAR-only tracking

- Simulate rolling scans (per-bin acquisition time during the 10 Hz rotation) as its own step, before any de-skewing or optimiser change.
- Start from the last accepted LiDAR pose and use scan timestamps (`dt`). Measure how much the robot moves between scans at varied commanded speeds and angular velocities.
- Investigate a simple constant-velocity pose prediction derived only from the last two valid LiDAR estimates; use a speed- and `dt`-aware innovation gate. Compare against the existing previous-pose-only baseline.
- On poor wall visibility, mark estimates invalid and retain the last accepted pose with an explicit age; do not silently publish it as current ground truth. On recovery, broaden candidate initialisation without jumping to a symmetric square-arena solution.
- Separate prediction from LiDAR measurement matching in interfaces, but do not implement IMU or wheel-odometry fusion now. A future predictor can accept other sensor inputs without changing `scan_matcher.py`.
- Label any published covariance as approximate local uncertainty (from the inverse information matrix), not a calibrated posterior; the current `initial_pose_sigma` is a fixed prior.

Acceptance: measure validity rate, localisation error, latency and relocalisation after temporary occlusion at low and high speeds.

## Milestone G — Real robot validation

- Re-measure the 20 mm LiDAR forward offset and verify yaw against the actual installed sensor and TF.
- Check the firmware's whole-degree angle binning for a heading offset, and whether far walls return reliably given the 13 mm wall-height margin.
- Measure range noise and dropout to replace the provisional `ms200` values.
- Compare physical wall ranges to the geometry, including ranges near walls, chassis occlusion and other robots. Keep physical motor commands separate from localisation testing until stationary checks pass.
- Confirm no conflicting `map -> odom` TF publisher runs alongside Jack's SLAM. Integrate with his navigation only after the independent estimator has measurable reliability.

## Closed-loop waypoint acceptance test (simulation done; hardware pending)

`ros2 run robot_control localisation_test` drives a waypoint route on `/localisation/pose` and `/localisation/valid` alone (never `/odom`), checks `/scan` for obstacles, and logs `run.yaml`, `ticks.csv`, `waypoints.csv` and `summary.yaml` under `log/localisation_test/<run id>/`. It is a dry run by default and then has no `/cmd_vel` publisher at all; the view is `DriverView` on port 8082. Pure logic: `robot_control/waypoints.py` (route and clearance) and `robot_control/waypoint_control.py` (controller, guards, state machine).

- **Route** from `arena.yaml` and `match.yaml`: start, staging (0.30 m from the home wall), four corners inset 0.30 m, return staging 0.30 m inward of the home stop, home stop 0.10 m inward of the `end` pose. The home stop is reached facing the home wall, so the summary reports `home_stop_reached` and `end_pose_reached` separately; the latter is never claimed.
- **Turn, drive, stop.** ALIGNING commands rotation only; MOVING drives straight forward only, because any sideways component sweeps the flanks beside the rear corners, outside the ±100° lidar view. A 0.5 s zero-command pause separates them. The only move closer than 0.08 m to a wall is the straight departure away from it; a turn at the start is refused, so readiness requires the start heading within 5°.
- **Faults latch** in every active state with a zero command published each tick until restart: invalid or stale localisation (counting a `False` that a later `True` overwrote), stale scan, pose jump, obstacle or unseen gap in the swept path, path outside the protected sector, no progress, waypoint or total time limit, another `/cmd_vel` publisher. Stopping distance uses the fastest command of the last second, the scan age and a provisional braking rate.
- **Simulation** (`scripts/localisation_route_sim.sh`, forced `ROS_LOCALHOST_ONLY=1`, refuses `ROS_DOMAIN_ID=20`) with ground truth from the existing benchmark, which now also fills `waypoints.csv`:

| Run | Outcome | True stop error | Estimate vs truth at stops | Localisation while running (RMSE / p95 / max) |
|---|---|---|---|---|
| ideal circuit | COMPLETE 7/7, 164 s | 3.7–4.0 cm | 0 | 0 |
| ms200 circuit, seeds 1–3 | COMPLETE 7/7 each, 163 s | 3.5–4.1 cm | ≤ 0.7 mm, ≤ 0.02° | 1.9–2.0 mm / 3.5–3.8 mm / 12.5 mm; heading max 1.1° |
| staging, turn test, corner1 (both profiles) | COMPLETE | 3.5–3.9 cm; turn headings 3.4–3.9° | ≤ 0.4 mm | similar |

Stop errors sit at the 4 cm arrival tolerance by design: the robot stops on entering it. Maximum command 0.10 m/s and 0.30 rad/s; no invalid messages; full end pose 0.13–0.14 m and about 170° away, correctly reported as not reached.

All eight injected faults (localisation node stopped, a `False` validity, a 1.6 m pose jump, simulator stopped, a second `/cmd_vel` publisher, a wall inside an enlarged braking margin, a ±30° protected sector, a 3 mm/s speed limit) ended ABORTED with the expected reason and about 85 consecutive published zero commands over the following 4 s, while valid localisation resumed. Stopping the simulator reports a stale pose first; the stale-scan reason itself is covered by unit tests. Fault injection also found that the node crashed when logging its abort (fixed).

**Limitations.** Braking, delay and clearance values are provisional. The rear beyond ±100° is blind: turns check it only against the known walls. Lidar returns closer than `range_min` (0.12 m) cannot confirm the region just ahead of the front edge. Not yet tested with opponents (Phase B) or on hardware; true accuracy on the robot needs tape or camera measurements in the `true_*` columns of `waypoints.csv`.

## Evaluation protocol and provisional targets

- **Scenarios:** nominal start, legal lateral extremes `±0.28 m`, intermediate offsets, inward-translated starts, small heading errors with physically collision-free positions, moving paths, increasing obstacle occlusion.
- **Metrics:** valid-initialisation fraction, time to first valid estimate, positional error/RMSE and p95, wrapped heading error/RMSE and p95, largest pose jump, wall inliers and wall diversity, scan rate, solver p50/p95 latency and stale-scan fraction.
- **Provisional clean-simulation targets:** position error < 0.03 m, yaw error < 3°, ≥95% successful initialisations, first reliable estimate within ~1 s, and processing fast enough to keep up with the 20 Hz scan stream. Treat these as acceptance criteria to measure, not established results.
- **Reproducibility:** record arena/sensor config, simulator world, start pose, random seed, noise/occlusion setting, test duration and code revision for each run. Report failure cases instead of weakening tests.

## Scope boundaries

Do not build SLAM, learn a new map, change Jack's navigation code, add IMU fusion, or use `/odom` as an estimator input. Do not push or merge until changes are reviewed and tested. Preserve existing other-world simulation behaviour and the current stable nominal-start benchmark.
