#!/usr/bin/env python3
"""Benchmark localisation against simulator ground truth, live or offline.

Live (default): listen to a running simulator and localisation node.

    source /ws/install/setup.bash
    python3 scripts/benchmark_localisation.py --duration 10 --csv /tmp/run.csv

Listens only. /sim/ground_truth is the simulator's true pose and is used here
for scoring, never published or passed on. Start this before the localisation
node to measure the time to the first valid estimate.

The simulator publishes truth every physics step, with the same stamp as any
scan taken in that step, and the pose does not change between steps. So each
estimate (stamped with its scan) is paired with the latest truth at or before
its stamp, if no older than --tolerance seconds (default 25 ms). Each
/localisation/diagnostics message carries the scan's stamp, its validity and
candidate pose, so every scan is scored, valid or not, along with processing
time and scan age; /scan stamps without a diagnostic count as skipped.

With --waypoints, the true_* and loc_err_* columns of a localisation_test
waypoints.csv are filled in from the same ground truth when recording stops:
true error is truth against the target, localisation error is the estimate
against truth. Stop this after localisation_test has written its summary.

Offline: deterministic trials with no ROS graph, using the simulator's and the
node's own functions (robot_sim.dynamics, robot_sim.lidar,
localisation.tracking) with scripted motion.

    python3 scripts/benchmark_localisation.py offline --suite quick --jobs 16

Writes run.yaml, trials.csv, scans.csv and summary.md under --out.
"""
import argparse
import bisect
import csv
import math
import os
import subprocess
import sys
import time

# Accuracy specification and the gross-error threshold for a false-valid estimate
SPEC_POSITION_M = 0.03
SPEC_HEADING_DEG = 3.0
GROSS_POSITION_M = 0.10
GROSS_HEADING_DEG = 5.0
# A trial initialises if its first valid estimate is in specification within this time
INIT_WINDOW_S = 2.0
NO_EVIDENCE = 'no scan points or walls'
# Offline only: a scan is observable if, at the true pose, enough points lie this close to
# a home or opposite wall and to a left or right wall. Evaluation only, never an estimator input.
OBSERVABLE_GATE_M = 0.10


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# Latest truth at or before each estimate's stamp; returns (pairs, unmatched estimates)
def pair(estimates, truths, tolerance):
    truths = sorted(truths)
    times = [t[0] for t in truths]
    pairs, unmatched = [], 0
    for est in estimates:
        j = bisect.bisect_right(times, est[0] + 1e-9) - 1
        if j < 0 or est[0] - times[j] > tolerance:
            unmatched += 1
        else:
            pairs.append((est, truths[j]))
    return pairs, unmatched


def stats(values):
    v = sorted(values)
    p95 = v[min(len(v) - 1, math.ceil(0.95 * len(v)) - 1)]
    return {
        'mean': sum(v) / len(v),
        'rmse': math.sqrt(sum(e * e for e in v) / len(v)),
        'max': v[-1],
        'p95': p95,
    }


def percentile(values, q):
    v = sorted(values)
    return v[min(len(v) - 1, max(0, math.ceil(q * len(v)) - 1))] if v else math.nan


def in_spec(row):
    return row['pos_err_m'] <= SPEC_POSITION_M and row['yaw_err_deg'] <= SPEC_HEADING_DEG


def gross(row):
    return row['pos_err_m'] > GROSS_POSITION_M or row['yaw_err_deg'] > GROSS_HEADING_DEG


# Per-scan rows (t, valid, reason, pos_err_m, yaw_err_deg, ...) to one trial's metrics
def summarise(rows, outage=None):
    valid = [r for r in rows if r['valid']]
    out = {'scans': len(rows), 'valid': len(valid),
           'coverage': len(valid) / len(rows) if rows else math.nan}
    for key, name in (('pos_err_m', 'pos'), ('yaw_err_deg', 'yaw')):
        s = stats([r[key] for r in valid]) if valid else {}
        for k in ('rmse', 'p95', 'max'):
            out[f'{name}_{k}'] = s.get(k, math.nan)
    out['in_spec'] = sum(in_spec(r) for r in valid)
    out['accurate_coverage'] = out['in_spec'] / len(rows) if rows else math.nan
    out['false_valid'] = sum(gross(r) for r in valid)
    out['out_of_spec'] = len(valid) - out['in_spec'] - out['false_valid']
    # A rejected scan whose candidate was in specification, when there was evidence to judge:
    # offline, the scan must be observable; live, it must merely have had points
    def judged(r):
        return r['observable'] if 'observable' in r else r['reason'] != NO_EVIDENCE
    out['false_invalid'] = sum(
        1 for r in rows if not r['valid'] and judged(r)
        and r['pos_err_m'] == r['pos_err_m'] and in_spec(r))
    if rows and 'observable' in rows[0]:
        observable = [r for r in rows if r['observable']]
        out['observable'] = len(observable)
        out['observable_coverage'] = (sum(r['valid'] for r in observable) / len(observable)
                                      if observable else math.nan)
        out['valid_unobservable'] = sum(r['valid'] and not r['observable'] for r in rows)
    first = valid[0] if valid else None
    out['first_valid_s'] = first['t'] if first else math.nan
    accurate = next((r for r in valid if in_spec(r)), None)
    out['first_accurate_s'] = accurate['t'] if accurate else math.nan
    out['init_success'] = bool(first and first['t'] <= INIT_WINDOW_S and in_spec(first))
    # Longest run of invalid scans after the first valid one, in seconds; 0 if none
    period = rows[1]['t'] - rows[0]['t'] if len(rows) > 1 else 0.0
    longest, run_start = 0.0, None
    for r in rows[rows.index(first):] if first else ():
        if r['valid']:
            if run_start is not None:
                longest = max(longest, r['t'] - run_start)
            run_start = None
        elif run_start is None:
            run_start = r['t']
    if run_start is not None:
        longest = max(longest, rows[-1]['t'] - run_start + period)
    out['longest_gap_s'] = longest if first else math.nan
    if outage:
        end = outage[1]
        during = [r for r in rows if outage[0] <= r['t'] < end]
        out['valid_in_outage'] = sum(r['valid'] for r in during)
        back = next((r for r in valid if r['t'] >= end and in_spec(r)), None)
        out['recovery_s'] = back['t'] - end if back else math.nan
        out['recovered'] = back is not None
    if rows and 'processing_ms' in rows[0]:
        times = [r['processing_ms'] for r in rows]
        out['proc_p50_ms'] = percentile(times, 0.5)
        out['proc_p95_ms'] = percentile(times, 0.95)
        out['proc_max_ms'] = max(times)
    return out


# ============================================================== live (ROS) mode

def live_main(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--duration', type=float, default=10.0, help='seconds to record')
    parser.add_argument('--tolerance', type=float, default=0.025,
                        help='max age of the truth paired with an estimate, seconds')
    parser.add_argument('--truth-topic', default='/sim/ground_truth',
                        help='nav_msgs/Odometry ground truth; never a drifting /odom')
    parser.add_argument('--csv', help='optional path for per-sample errors')
    parser.add_argument('--scans-csv', help='optional path for per-scan diagnostics and errors')
    parser.add_argument('--waypoints', help="a localisation_test waypoints.csv to fill with truth")
    args = parser.parse_args(argv)
    if not (math.isfinite(args.duration) and args.duration > 0):
        parser.error('--duration must be positive')

    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init()
    rec = _make_recorder(args.truth_topic)
    try:
        while rclpy.ok() and rec.elapsed() < args.duration:
            rclpy.spin_once(rec, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Ctrl-C can invalidate the context inside spin_once; still report
        if rclpy.ok():
            raise
    finally:
        rec.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if report(rec, args) else 1)


def _make_recorder(truth_topic):
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool

    def stamp_s(header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def pose_of(msg):
        p = msg.pose.pose
        return stamp_s(msg.header), p.position.x, p.position.y, yaw_of(p.orientation)

    class Recorder(Node):

        def __init__(self):
            super().__init__('localisation_benchmark')
            self.estimates, self.truths, self.valid = [], [], []
            self.diagnostics, self.scan_stamps = [], []
            self.start = self.get_clock().now()
            self.first_valid_s = None
            self.truth_topic = truth_topic
            self.create_subscription(PoseWithCovarianceStamped, '/localisation/pose',
                                     lambda m: self.estimates.append(pose_of(m)), 10)
            self.create_subscription(Odometry, truth_topic,
                                     lambda m: self.truths.append(pose_of(m)), 200)
            self.create_subscription(Bool, '/localisation/valid', self.on_valid, 10)
            self.create_subscription(DiagnosticArray, '/localisation/diagnostics',
                                     self.on_diagnostics, 50)
            self.create_subscription(LaserScan, '/scan',
                                     lambda m: self.scan_stamps.append(stamp_s(m.header)), 50)

        def elapsed(self):
            return (self.get_clock().now() - self.start).nanoseconds * 1e-9

        def on_valid(self, msg):
            self.valid.append(msg.data)
            if msg.data and self.first_valid_s is None:
                self.first_valid_s = self.elapsed()

        def on_diagnostics(self, msg):
            for status in msg.status:
                values = {kv.key: kv.value for kv in status.values}
                values['stamp'] = stamp_s(msg.header)
                values['reason'] = status.message
                self.diagnostics.append(values)

    return Recorder()


# Diagnostics paired with truth, one row per scan, in the offline row format
def diagnostic_rows(diagnostics, truths, tolerance):
    with_pose = [d for d in diagnostics if 'candidate_x_m' in d]
    estimates = [(d['stamp'], float(d['candidate_x_m']), float(d['candidate_y_m']),
                  math.radians(float(d['candidate_yaw_deg'])), d) for d in with_pose]
    by_stamp = {id(est[4]): truth for est, truth in pair(estimates, truths, tolerance)[0]}
    rows = []
    t0 = diagnostics[0]['stamp'] if diagnostics else 0.0
    for d in diagnostics:
        truth = by_stamp.get(id(d))
        row = {'t': d['stamp'] - t0, 'stamp': d['stamp'], 'valid': d['valid'] == 'True',
               'reason': d['reason'], 'processing_ms': float(d['processing_ms']),
               'scan_age_ms': float(d['scan_age_ms']), 'pos_err_m': math.nan,
               'yaw_err_deg': math.nan, 'inlier_count': int(d.get('inlier_count', 0))}
        if truth is not None:
            x, y, yaw = (float(d['candidate_x_m']), float(d['candidate_y_m']),
                         math.radians(float(d['candidate_yaw_deg'])))
            row['truth_age_ms'] = (d['stamp'] - truth[0]) * 1e3
            row['pos_err_m'] = math.hypot(x - truth[1], y - truth[2])
            row['yaw_err_deg'] = math.degrees(abs(wrap(yaw - truth[3])))
        elif row['valid']:
            continue
        rows.append(row)
    return rows


# Fill a localisation_test waypoints.csv with simulator truth at each settled stamp
def fill_waypoints(path, truths, tolerance):
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        fields, rows = reader.fieldnames, list(reader)
    lines = []
    for row in rows:
        if not row['pose_stamp'] or not row['est_x']:
            lines.append(f"  {row['wp_name']:<15} {row['outcome']}")
            continue
        est = (float(row['pose_stamp']), float(row['est_x']), float(row['est_y']),
               math.radians(float(row['est_yaw_deg'])))
        pairs, _ = pair([est], truths, tolerance)
        if not pairs:
            lines.append(f"  {row['wp_name']:<15} {row['outcome']}, no truth within tolerance")
            continue
        _, tx, ty, tyaw = pairs[0][1]
        gx, gy = float(row['target_x']), float(row['target_y'])
        row.update(true_x=round(tx, 4), true_y=round(ty, 4), true_yaw_deg=round(math.degrees(tyaw), 2),
                   true_err_m=round(math.hypot(gx - tx, gy - ty), 4),
                   loc_err_m=round(math.hypot(est[1] - tx, est[2] - ty), 4),
                   loc_err_yaw_deg=round(math.degrees(abs(wrap(est[3] - tyaw))), 3),
                   truth_source='sim')
        if row['target_yaw_deg']:
            row['true_err_yaw_deg'] = round(
                math.degrees(abs(wrap(math.radians(float(row['target_yaw_deg'])) - tyaw))), 2)
        lines.append(f"  {row['wp_name']:<15} {row['outcome']:<8} estimated {float(row['est_err_m']):.4f} m"
                     f"  true {row['true_err_m']:.4f} m  localisation {row['loc_err_m']:.4f} m"
                     f" / {row['loc_err_yaw_deg']:.2f} deg")
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fields)
        writer.writeheader()
        writer.writerows(rows)
    print(f'waypoints ({path}):')
    print('\n'.join(lines))


def report(rec, args):
    tolerance = args.tolerance
    pairs, unmatched = pair(rec.estimates, rec.truths, tolerance)
    print(f'estimates {len(rec.estimates)}, ground truth {len(rec.truths)} from {rec.truth_topic}, '
          f'paired {len(pairs)}, unmatched {unmatched} (tolerance {tolerance * 1e3:.0f} ms)')

    n_valid = sum(rec.valid)
    print(f'validity: {n_valid}/{len(rec.valid)} true, {len(rec.valid) - n_valid} invalid'
          + (f', fraction {n_valid / len(rec.valid):.3f}' if rec.valid else ''))
    print('first valid: ' + (f'{rec.first_valid_s:.2f} s after start'
                             if rec.first_valid_s is not None else 'never'))

    rows = []
    for (te, xe, ye, he), (tt, xt, yt, ht) in pairs:
        rows.append((te, xe, ye, he, xt, yt, ht,
                     math.hypot(xe - xt, ye - yt), abs(wrap(he - ht))))

    if rows:
        last = rows[-1]
        print(f'last estimate x={last[1]:+.4f} y={last[2]:+.4f} yaw={math.degrees(last[3]):.2f} deg')
        print(f'last truth    x={last[4]:+.4f} y={last[5]:+.4f} yaw={math.degrees(last[6]):.2f} deg')
        p = stats([r[7] for r in rows])
        h = stats([math.degrees(r[8]) for r in rows])
        print('position error (m):   ' + '  '.join(f'{k} {v:.4f}' for k, v in p.items()))
        print('heading error (deg):  ' + '  '.join(f'{k} {v:.3f}' for k, v in h.items()))
    else:
        print('no paired samples: no errors to report')

    if rec.diagnostics:
        scans = diagnostic_rows(rec.diagnostics, rec.truths, tolerance)
        # Scans from the first diagnostic on, so a node started late is not counted as skipping
        seen = {d['stamp'] for d in rec.diagnostics}
        since = [s for s in rec.scan_stamps if s >= min(seen)]
        skipped = sum(1 for s in since if s not in seen)
        print(f'per scan: {len(rec.diagnostics)} diagnostics for {len(since)} scans received '
              f'here since the first, {skipped} without a diagnostic (skipped)')
        if scans:
            m = summarise(scans)
            print(f"  coverage {m['coverage']:.3f}, in spec {m['in_spec']}, "
                  f"out of spec {m['out_of_spec']}, false valid {m['false_valid']}, "
                  f"false invalid {m['false_invalid']}, longest gap {m['longest_gap_s']:.2f} s")
            held = [r['truth_age_ms'] for r in scans if 'truth_age_ms' in r]
            if held:
                exact = sum(a == 0.0 for a in held)
                print(f'  truth pairing: {exact}/{len(held)} at the identical stamp, '
                      f'oldest truth held {max(held):.1f} ms (the pose is constant between steps)')
            ages = [r['scan_age_ms'] for r in scans]
            print(f"  processing ms p50 {m['proc_p50_ms']:.1f} p95 {m['proc_p95_ms']:.1f} "
                  f"max {m['proc_max_ms']:.1f}; scan age at receipt ms p50 "
                  f"{percentile(ages, 0.5):.1f} p95 {percentile(ages, 0.95):.1f} max {max(ages):.1f}")
        if args.scans_csv:
            write_csv(args.scans_csv, scans)
            print(f'wrote {len(scans)} rows to {args.scans_csv}')

    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['stamp_s', 'est_x', 'est_y', 'est_yaw', 'true_x', 'true_y',
                        'true_yaw', 'pos_err_m', 'yaw_err_rad'])
            w.writerows(rows)
        print(f'wrote {len(rows)} rows to {args.csv}')
    if args.waypoints:
        try:
            fill_waypoints(args.waypoints, rec.truths, tolerance)
        except FileNotFoundError:
            print(f'no waypoints file at {args.waypoints}')
    return bool(rows)


def write_csv(path, rows):
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fields)
        writer.writeheader()
        writer.writerows(rows)


# ================================================================ offline mode

DURATION_S = 12.0

# Map-frame starts; the estimator's prior is always the nominal one from match.yaml
STARTS = {
    'nominal': (0.0, -1.15, 90.0),
    'offset': (-0.28, -1.13, 95.0),
}

# Body-frame (duration s, vx, vy, wz) segments, applied in order
MOTIONS = {
    'stationary': [(12.0, 0.0, 0.0, 0.0)],
    'forward': [(1.0, 0.0, 0.0, 0.0), (5.0, 0.3, 0.0, 0.0), (6.0, 0.0, 0.0, 0.0)],
    'strafe': [(1.0, 0.0, 0.0, 0.0), (1.5, 0.3, 0.0, 0.0), (2.0, 0.0, 0.3, 0.0),
               (4.0, 0.0, -0.3, 0.0), (3.5, 0.0, 0.0, 0.0)],
    'rotate': [(1.0, 0.0, 0.0, 0.0), (1.5, 0.3, 0.0, 0.0), (7.0, 0.0, 0.0, 1.5),
               (2.5, 0.0, 0.0, 0.0)],
    'rotate_slow': [(1.0, 0.0, 0.0, 0.0), (1.5, 0.3, 0.0, 0.0), (9.0, 0.0, 0.0, 0.5),
                    (0.5, 0.0, 0.0, 0.0)],
    'rotate_fast': [(1.0, 0.0, 0.0, 0.0), (1.5, 0.3, 0.0, 0.0), (3.0, 0.0, 0.0, 3.0),
                    (6.5, 0.0, 0.0, 0.0)],
    # Drive to the middle of the arena and stay, away from every wall
    'centre_hold': [(1.0, 0.0, 0.0, 0.0), (3.83, 0.3, 0.0, 0.0), (7.17, 0.0, 0.0, 0.0)],
}

# Static opponents placed against walls in the robot's view (map x, y, yaw degrees)
NEAR_WALL = [(0.0, 1.15, -90.0), (1.15, -0.75, 180.0), (-1.15, -0.75, 0.0)]

# Changes from a LiDAR profile; opponents move at the simulator's default limits
SCENARIOS = {
    'ideal': {'profile': 'ideal'},
    'ms200': {'profile': 'ms200'},
    'noise30': {'profile': 'ms200', 'noise_std_m': 0.030},
    'dropout30': {'profile': 'ms200', 'dropout_prob': 0.30},
    'static1': {'profile': 'ms200', 'opponents': 1, 'moving': False},
    'static3': {'profile': 'ms200', 'opponents': 3, 'moving': False},
    'moving3': {'profile': 'ms200', 'opponents': 3, 'moving': True},
    'combined': {'profile': 'ms200', 'noise_std_m': 0.030, 'dropout_prob': 0.10,
                 'opponents': 3, 'moving': True},
    'nearwall3': {'profile': 'ms200', 'placed': NEAR_WALL},
    'blackout': {'profile': 'ms200', 'outage_s': (4.0, 5.5)},
    'underconstrained': {'profile': 'ms200', 'blind_sectors_deg': ((-180.0, -20.0),
                                                                   (20.0, 180.0))},
    # Only the side sectors: from the start, both visible walls are parallel
    'parallel_only': {'profile': 'ms200', 'blind_sectors_deg': ((-180.0, -110.0),
                                                                (-70.0, 70.0), (110.0, 180.0))},
    # Wider sweeps, for the full suite or targeted runs
    'noise5': {'profile': 'ms200', 'noise_std_m': 0.005},
    'noise15': {'profile': 'ms200', 'noise_std_m': 0.015},
    'dropout10': {'profile': 'ms200', 'dropout_prob': 0.10},
    'moving1': {'profile': 'ms200', 'opponents': 1, 'moving': True},
    'blackout01': {'profile': 'ms200', 'outage_s': (4.0, 4.1)},
    'blackout025': {'profile': 'ms200', 'outage_s': (4.0, 4.25)},
    'blackout05': {'profile': 'ms200', 'outage_s': (4.0, 4.5)},
    'blackout10': {'profile': 'ms200', 'outage_s': (4.0, 5.0)},
}

SUITES = {
    'quick': {'scenarios': ['ideal', 'ms200', 'noise30', 'dropout30', 'static1', 'static3',
                            'moving3', 'combined', 'nearwall3', 'blackout',
                            'underconstrained'],
              'motions': ['stationary', 'forward', 'strafe', 'rotate'],
              'seeds': [1, 2, 3]},
}


def _ms200_parameters():
    import yaml
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('robot_sim'), 'config', 'ms200.yaml')
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)['sim_node']['ros__parameters']


# The scan model and physics rate a scenario uses, matching sim_node's for its profile
def scenario_model(spec):
    from robot_sim.lidar import ScanModel
    if spec['profile'] == 'ideal':
        model, rate = ScanModel(), 20.0
    else:
        p = _ms200_parameters()
        model = ScanModel(beams=p['scan_beams'], rate_hz=p['scan_rate'],
                          range_min=p['scan_range_min'], range_max=p['scan_range_max'],
                          missing_return=p['scan_missing_return'],
                          noise_std_m=p['scan_noise_std_m'], dropout_prob=p['scan_dropout_prob'],
                          range_quantum_m=p['scan_range_quantum_m'])
        rate = p['rate']
    changes = {k: spec[k] for k in ('noise_std_m', 'dropout_prob', 'blind_sectors_deg')
               if k in spec}
    if changes:
        model = ScanModel(**{**model.__dict__, **changes})
    return model, rate


def command_at(motion, t):
    for duration, vx, vy, wz in motion:
        if t < duration - 1e-9:
            return vx, vy, wz
        t -= duration
    return 0.0, 0.0, 0.0


_WORKER = {}
# Benchmark-only overrides of localisation.yaml, {(section, key): value}, set before forking
OVERRIDES = {}


def _worker_state():
    if not _WORKER:
        from localisation.frames import load_arena_frame, load_match_config
        from localisation.sensors import lidar_mount, load_sensor_config
        from localisation.tracking import load_localisation_config, tracking_setup
        from robot_sim import world
        arena = load_arena_frame()
        sensors = load_sensor_config()
        translation, rotation = lidar_mount(sensors)
        config = load_localisation_config()
        for (section, key), value in OVERRIDES.items():
            if key not in config.get(section, {}):
                raise ValueError(f'unknown setting {section}.{key}')
            config[section][key] = value
        _WORKER.update(
            arena=arena, walls=world.load('competition_arena')['segments'],
            footprint=tuple(sensors['robot']['footprint_m']),
            lidar=(translation[:2], rotation[2]),
            setup=tracking_setup(arena, sensors, config, load_match_config()))
    return _WORKER


# Ablations enforce a prefix of tracking.CHECKS: E0 none (the baseline) ... E4 all (the node)
CONFIGS = ('E0', 'E1', 'E2', 'E3', 'E4')


# One deterministic trial: (scenario, start, motion, seed, duration, config) -> per-scan rows
def run_trial(trial):
    import random
    from localisation.scan_matcher import preprocess_scan, wall_residuals
    from localisation.tracking import CHECKS, TrackState, assess, localise_scan, next_state
    from robot_sim.collision import motion_collides
    from robot_sim.dynamics import (Opponent, OpponentConfig, arena_bounds, integrate_pose,
                                    opponent_segments, pose_is_clear, spawn_opponents,
                                    step_opponents)
    from robot_sim.lidar import (apply_sensor_errors, beam_angles, lidar_world_pose,
                                 simulate_ranges)

    scenario, start, motion_name, seed, duration, config_name = trial
    enforce = CHECKS[:CONFIGS.index(config_name)]
    spec = SCENARIOS[scenario]
    state = _worker_state()
    arena, walls, footprint, setup = (state['arena'], state['walls'], state['footprint'],
                                      state['setup'])
    lidar_offset, lidar_yaw = state['lidar']
    model, rate = scenario_model(spec)
    steps_per_scan = round(rate / model.rate_hz)
    if abs(steps_per_scan * model.rate_hz - rate) > 1e-6:
        raise ValueError('physics rate must be a whole multiple of the scan rate')
    dt = 1.0 / rate

    sx, sy, syaw = STARTS[start]
    pose = (sx, sy, math.radians(syaw))
    ours = [(pose, footprint)]
    bounds = arena_bounds(arena)
    moving = spec.get('moving', False)
    config = OpponentConfig(count=spec.get('opponents', 0), seed=seed,
                            **({} if moving else {'max_speed_m_s': 0.0, 'max_turn_rad_s': 0.0}))
    if 'placed' in spec:
        opponents = [Opponent((x, y, math.radians(yaw)), random.Random(0))
                     for x, y, yaw in spec['placed']]
        bodies = []
        for o in opponents:
            if not pose_is_clear(o.pose, config.footprint_m, walls, bounds, ours + bodies):
                raise ValueError(f'placed opponent {o.pose} is not clear')
            bodies.append((o.pose, config.footprint_m))
    else:
        opponents = spawn_opponents(config, arena, walls, ours)

    lidar_rng = random.Random(seed)
    angles = beam_angles(model.beams)
    increment = 2.0 * math.pi / model.beams
    motion = MOTIONS[motion_name]
    outage = spec.get('outage_s')
    min_wall = int(setup.config['scan_matching']['min_inliers_per_wall'])
    track = TrackState()
    rows = []

    for k in range(round(duration / dt) + 1):
        if k:
            vx, vy, wz = command_at(motion, (k - 1) * dt)
            target = integrate_pose(pose, vx, vy, wz, dt)
            if not motion_collides(pose, target, footprint, walls,
                                   bodies=[(o.pose, config.footprint_m) for o in opponents]):
                pose = target
            if opponents and moving:
                step_opponents(opponents, dt, config, walls, bounds, [(pose, footprint)])
        if k % steps_per_scan:
            continue

        t = k * dt
        lidar_pose = lidar_world_pose(pose, lidar_offset, lidar_yaw)
        segments = walls + opponent_segments(opponents, config.footprint_m)
        ideal = simulate_ranges(lidar_pose, model.beams, segments, model.range_max)
        ranges = apply_sensor_errors(ideal, angles, model, lidar_rng)
        if outage and outage[0] <= t < outage[1]:
            ranges = [model.missing_value] * model.beams
        occluded = 0.0
        if opponents:
            walls_only = simulate_ranges(lidar_pose, model.beams, walls, model.range_max)
            occluded = sum(a < b - 1e-9 for a, b in zip(ideal, walls_only)) / model.beams

        observable = _observable(
            preprocess_scan(ranges, -math.pi, increment, setup.lidar_translation, setup.lidar_yaw,
                            setup.usable_sector, model.range_min, model.range_max),
            pose, setup.walls, min_wall, wall_residuals)

        initialising, lost_before = track.pose is None, track.lost
        began = time.perf_counter()
        try:
            result, points = localise_scan(setup, track.pose, ranges, -math.pi, increment,
                                           model.range_min, model.range_max)
            matched = time.perf_counter()
            assessment = assess(setup, result, track, t, ranges, -math.pi, increment,
                                model.range_min, model.range_max, enforce)
            track = next_state(track, result, assessment, t, enforce)
        except (ValueError, TypeError, ArithmeticError) as error:
            result, points, assessment = None, 0, None
            matched = time.perf_counter()
            reason = str(error)
        done = time.perf_counter()

        row = {'scenario': scenario, 'start': start, 'motion': motion_name, 'seed': seed,
               'config': config_name, 't': round(t, 6), 'initialising': initialising,
               'lost_before': lost_before, 'outage': bool(outage and outage[0] <= t < outage[1]),
               'true_x': pose[0], 'true_y': pose[1], 'true_yaw_deg': math.degrees(pose[2]),
               'occluded_fraction': occluded, 'observable': observable, 'point_count': points,
               'processing_ms': (done - began) * 1e3, 'matching_ms': (matched - began) * 1e3,
               'checks_ms': (done - matched) * 1e3}
        if result is None:
            row.update(valid=False, reason=reason, pos_err_m=math.nan, yaw_err_deg=math.nan)
        else:
            ex, ey, eyaw = result.pose
            supported = sum(n >= min_wall for n in result.wall_inliers.values())
            row.update(valid=assessment.valid, reason=assessment.reason,
                       matcher_valid=result.valid, est_x=ex, est_y=ey,
                       est_yaw_deg=math.degrees(eyaw),
                       pos_err_m=math.hypot(ex - pose[0], ey - pose[1]),
                       yaw_err_deg=math.degrees(abs(wrap(eyaw - pose[2]))),
                       rms_error_m=result.rms_error_m, inlier_count=result.inlier_count,
                       supported_walls=supported, iterations=result.iterations,
                       **{f'inliers_{w}': n for w, n in result.wall_inliers.items()},
                       **{f'check_{c}': ok for c, ok in assessment.passed.items()},
                       **assessment.details)
        rows.append(row)

    return rows


# Whether the scan constrains the pose at the truth: both wall directions well supported
def _observable(points, truth, walls, min_points, wall_residuals):
    counts = {name: 0 for name in walls}
    for match in wall_residuals(points, truth, walls):
        if match is not None and abs(match[1]) <= OBSERVABLE_GATE_M:
            counts[match[0]] += 1
    return (max(counts['home'], counts['opposite']) >= min_points
            and max(counts['left'], counts['right']) >= min_points)


def _trial_summary(rows):
    spec = SCENARIOS[rows[0]['scenario']]
    summary = {k: rows[0][k] for k in ('scenario', 'start', 'motion', 'seed', 'config')}
    summary.update(summarise(rows, spec.get('outage_s')))
    summary['max_occluded_fraction'] = max(r['occluded_fraction'] for r in rows)
    return summary


def _fmt(value, digits):
    return '–' if value != value else f'{value:.{digits}f}'


# The most common reasons for rejecting a scan, as 'reason n; reason n'
def _reasons(rows, top=3):
    counts = {}
    for r in rows:
        if not r['valid']:
            counts[r['reason']] = counts.get(r['reason'], 0) + 1
    return '; '.join(f'{k} {n}' for k, n in sorted(counts.items(), key=lambda kv: -kv[1])[:top])


def _row_cells(rows, ts):
    m = summarise(rows)
    gross_trials = sum(t['false_valid'] > 0 for t in ts)
    recovered = [t for t in ts if 'recovered' in t]
    times = [t['recovery_s'] for t in recovered if t['recovered']]
    return (f"| {len(ts)} | {m['scans']} | {100 * m['coverage']:.1f}% | "
            f"{100 * m['accurate_coverage']:.1f}% | {sum(t['init_success'] for t in ts)}/{len(ts)} | "
            f"{_fmt(1e3 * m['pos_rmse'], 1)} / {_fmt(1e3 * m['pos_p95'], 1)} | "
            f"{_fmt(m['yaw_rmse'], 3)} / {_fmt(m['yaw_p95'], 3)} | {m['false_valid']} | "
            f"{gross_trials}/{len(ts)} | {m['false_invalid']} | "
            + (f"{len(times)}/{len(recovered)}, ≤ {_fmt(max(times), 2)} s | " if times else
               (f'0/{len(recovered)} | ' if recovered else '– | '))
            + f"{_reasons(rows) or '–'} |")


TABLE_HEAD = ('| Trials | Scans | Valid | Accurate valid | Init | Pos RMSE / p95 mm | '
              'Yaw RMSE / p95 ° | Gross false-valid scans | Trials with gross | '
              'False invalid | Recovered | Rejection reasons |')


# Pooled per-scenario and per-configuration table, in the order the trials ran
def scenario_table(all_rows, trials):
    lines = ['| Scenario | Config ' + TABLE_HEAD, '|' + '---|' * 14]
    keys = list(dict.fromkeys((t['scenario'], t['config']) for t in trials))
    for scenario, config in keys:
        rows = [r for r in all_rows if (r['scenario'], r['config']) == (scenario, config)]
        ts = [t for t in trials if (t['scenario'], t['config']) == (scenario, config)]
        lines.append(f'| {scenario} | {config} ' + _row_cells(rows, ts))
    return '\n'.join(lines)


# Every scenario of the run pooled, one line per configuration
def config_table(all_rows, trials):
    lines = ['| Config ' + TABLE_HEAD, '|' + '---|' * 13]
    for config in dict.fromkeys(t['config'] for t in trials):
        lines.append(f'| {config} ' + _row_cells([r for r in all_rows if r['config'] == config],
                                                 [t for t in trials if t['config'] == config]))
    return '\n'.join(lines)


# Which checks would have rejected the baseline's gross false-valid scans. Checks are
# evaluated along E0's own trajectory, so after E0 accepts a wrong pose the continuity check
# compares with that wrong pose; the onset of each episode is the fair comparison.
def attribution_table(all_rows):
    from localisation.tracking import CHECKS
    e0 = [r for r in all_rows if r['config'] == 'E0']
    gross_rows, onsets = [], []
    previous = {}
    for r in e0:
        key = (r['scenario'], r['start'], r['motion'], r['seed'])
        bad = r['valid'] and gross(r)
        if bad:
            gross_rows.append(r)
            if not previous.get(key):
                onsets.append(r)
        previous[key] = bad
    if not gross_rows:
        return 'No gross false-valid scans in E0.'
    lines = ['| Scenario | | Count | ' + ' | '.join(f'{c} rejects' for c in CHECKS)
             + ' | Any rejects |', '|' + '---|' * (len(CHECKS) + 4)]
    for scenario in dict.fromkeys(r['scenario'] for r in gross_rows):
        for label, group in (('scans', gross_rows), ('onsets', onsets)):
            rs = [r for r in group if r['scenario'] == scenario]
            fails = [sum(not r[f'check_{c}'] for r in rs) for c in CHECKS]
            caught = sum(any(not r[f'check_{c}'] for c in CHECKS) for r in rs)
            lines.append(f'| {scenario} | E0 gross {label} | {len(rs)} | '
                         + ' | '.join(map(str, fails)) + f' | {caught} |')
    return '\n'.join(lines)


# Processing time per configuration: first-scan initialisation, then tracking
def latency_table(all_rows):
    lines = ['| Config | Init p50 / p95 / max ms | Tracking p50 / p95 / max ms | '
             'Checks p50 / p95 ms |', '|---|---|---|---|']
    for config in dict.fromkeys(r['config'] for r in all_rows):
        rs = [r for r in all_rows if r['config'] == config]
        init = [r['processing_ms'] for r in rs if r['initialising']]
        track = [r['processing_ms'] for r in rs if not r['initialising']]
        checks = [r['checks_ms'] for r in rs]

        def triple(v):
            return (f'{percentile(v, 0.5):.1f} / {percentile(v, 0.95):.1f} / {max(v):.1f}'
                    if v else '–')
        lines.append(f'| {config} | {triple(init)} | {triple(track)} | '
                     f'{percentile(checks, 0.5):.1f} / {percentile(checks, 0.95):.1f} |')
    return '\n'.join(lines)


# Tuples to lists, recursively, so YAML stays plain
def _plain(value):
    if isinstance(value, dict):
        return {k: _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    return value


def _revision(given):
    if given:
        return given
    try:
        here = os.path.dirname(os.path.abspath(__file__))
        return subprocess.run(['git', '-C', here, 'rev-parse', '--short', 'HEAD'],
                              capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return 'unknown'


def offline_main(argv):
    parser = argparse.ArgumentParser(prog='benchmark_localisation.py offline',
                                     description='Deterministic offline localisation trials')
    parser.add_argument('--suite', choices=sorted(SUITES), default='quick')
    parser.add_argument('--scenarios', help='comma-separated, instead of the suite\'s')
    parser.add_argument('--starts', default=','.join(STARTS))
    parser.add_argument('--motions', help='comma-separated, instead of the suite\'s')
    parser.add_argument('--configs', default='E4',
                        help=f"comma-separated from {','.join(CONFIGS)}; E4 is the node")
    parser.add_argument('--seeds', help='comma-separated, instead of the suite\'s')
    parser.add_argument('--duration', type=float, default=DURATION_S,
                        help='seconds per trial; motions end stationary')
    parser.add_argument('--jobs', type=int, default=os.cpu_count() or 1,
                        help='parallel trials; use 1 for representative processing times')
    parser.add_argument('--out', default=os.path.join(
        '/ws/log/localisation_benchmark', time.strftime('%Y%m%d-%H%M%S')))
    parser.add_argument('--revision', help='code revision to record (default: git, if available)')
    parser.add_argument('--no-scans-csv', action='store_true', help='skip the per-scan CSV')
    parser.add_argument('--set', action='append', default=[], metavar='SECTION.KEY=VALUE',
                        help='override a localisation.yaml value for this run only')
    args = parser.parse_args(argv)
    import yaml
    for item in args.set:
        name, _, value = item.partition('=')
        section, _, key = name.partition('.')
        OVERRIDES[(section, key)] = yaml.safe_load(value)

    suite = SUITES[args.suite]
    scenarios = args.scenarios.split(',') if args.scenarios else suite['scenarios']
    seeds = [int(s) for s in args.seeds.split(',')] if args.seeds else suite['seeds']
    starts = args.starts.split(',')
    motions = args.motions.split(',') if args.motions else suite['motions']
    configs = args.configs.split(',')
    for name, known in ((scenarios, SCENARIOS), (starts, STARTS), (motions, MOTIONS),
                        (configs, CONFIGS)):
        unknown = set(name) - set(known)
        if unknown:
            parser.error(f'unknown {sorted(unknown)}; known: {sorted(known)}')
    trials = [(sc, st, mo, se, args.duration, co) for sc in scenarios for co in configs
              for st in starts for mo in motions for se in seeds]

    os.makedirs(args.out, exist_ok=True)
    began = time.time()
    if args.jobs > 1:
        from multiprocessing import Pool
        with Pool(args.jobs) as pool:
            results = pool.map(run_trial, trials, chunksize=1)
    else:
        results = [run_trial(t) for t in trials]
    elapsed = time.time() - began

    all_rows = [r for rows in results for r in rows]
    summaries = [_trial_summary(rows) for rows in results]
    table = '\n\n'.join((scenario_table(all_rows, summaries),
                         config_table(all_rows, summaries),
                         attribution_table(all_rows), latency_table(all_rows)))

    state = _worker_state()
    with open(os.path.join(args.out, 'run.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump({
            'revision': _revision(args.revision), 'suite': args.suite, 'jobs': args.jobs,
            'wall_time_s': round(elapsed, 1), 'trials': len(trials), 'scans': len(all_rows),
            'duration_s': args.duration, 'configs': configs, 'seeds': seeds, 'starts': {s: list(STARTS[s]) for s in starts},
            'motions': {m: _plain(MOTIONS[m]) for m in motions},
            'scenarios': {s: _plain(SCENARIOS[s]) for s in scenarios},
            'localisation': state['setup'].config,
            'overrides': [f'{s}.{k}={v}' for (s, k), v in OVERRIDES.items()],
            'criteria': {'spec_position_m': SPEC_POSITION_M, 'spec_heading_deg': SPEC_HEADING_DEG,
                         'gross_position_m': GROSS_POSITION_M,
                         'gross_heading_deg': GROSS_HEADING_DEG, 'init_window_s': INIT_WINDOW_S},
        }, f, sort_keys=False)
    write_csv(os.path.join(args.out, 'trials.csv'), summaries)
    if not args.no_scans_csv:
        write_csv(os.path.join(args.out, 'scans.csv'), all_rows)
    with open(os.path.join(args.out, 'summary.md'), 'w', encoding='utf-8') as f:
        f.write(table + '\n')
    print(table)
    print(f'\n{len(trials)} trials, {len(all_rows)} scans in {elapsed:.0f} s '
          f'with {args.jobs} jobs; results in {args.out}')


def main():
    if len(sys.argv) > 1 and sys.argv[1] == 'offline':
        offline_main(sys.argv[2:])
    else:
        live_main(sys.argv[1:])


if __name__ == '__main__':
    main()
