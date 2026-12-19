# ws/src/localisation/localisation/tracking.py

"""Per-scan localisation, shared by the ROS node and the offline benchmark.

localise_scan picks the initial guesses and runs preprocessing and matching.
assess checks the matched candidate against the walls and the last accepted pose
(validation.py); track_scan combines both and returns the next state. The node
enforces every check; the benchmark can enforce a prefix of CHECKS to measure
each one's effect. The benchmark reproduces the node exactly without ROS.
"""

import math
from dataclasses import dataclass

import yaml

from localisation import validation
from localisation.frames import ArenaFrame, Pose, get_config_path, match_pose
from localisation.scan_matcher import ScanMatchResult, match_scan, preprocess_scan
from localisation.sensors import lidar_mount

# Checks in the order they were added; enforcing CHECKS[:k] gives ablation E<k>
CHECKS = ('feasibility', 'range', 'observability', 'continuity')


@dataclass(frozen=True)
class TrackingSetup:
    walls: dict
    config: dict
    lidar_translation: tuple
    lidar_yaw: float
    usable_sector: tuple
    initial_pose: Pose
    initial_seeds: tuple
    arena: ArenaFrame
    footprint: tuple


# The last accepted LiDAR pose and its scan stamp; lost once continuity cannot be trusted
@dataclass(frozen=True)
class TrackState:
    pose: Pose | None = None
    stamp: float | None = None
    lost: bool = False


@dataclass(frozen=True)
class Assessment:
    valid: bool
    reason: str
    # Every evaluated check's result, enforced or not, and the numbers behind it
    passed: dict
    details: dict


# Load the scan matching configuration from the installed ROS package
def load_localisation_config():
    with get_config_path('localisation.yaml').open(encoding='utf-8') as stream:
        return yaml.safe_load(stream)


# Initial guesses cover the permitted lateral starting positions
def initial_seeds(arena: ArenaFrame, initial_pose: Pose, footprint) -> list:
    forward, _, heading = arena.pose_to_arena(*initial_pose)
    lateral_min, lateral_max = arena.start_lateral_bounds(footprint[1])

    return [
        arena.pose_to_map(forward, lateral, heading)
        for lateral in (lateral_min, lateral_min / 2.0, lateral_max / 2.0, lateral_max)
    ]


# Everything the estimator needs, from the configuration files only, never from truth
def tracking_setup(arena: ArenaFrame, sensors, config, match) -> TrackingSetup:
    translation, rotation = lidar_mount(sensors)
    footprint = tuple(float(v) for v in sensors['robot']['footprint_m'])
    initial_pose = match_pose(arena, footprint[0], match, 'start')

    return TrackingSetup(
        walls=arena.wall_segments(),
        config=config,
        lidar_translation=translation,
        lidar_yaw=rotation[2],
        usable_sector=tuple(sensors['lidar']['usable_sector_deg']),
        initial_pose=initial_pose,
        initial_seeds=tuple(initial_seeds(arena, initial_pose, footprint)),
        arena=arena,
        footprint=footprint,
    )


# Match one scan: from the home-wall prior until the first valid match, then from the last
def localise_scan(
    setup: TrackingSetup,
    previous_pose,
    ranges,
    angle_min,
    angle_increment,
    range_min,
    range_max,
) -> tuple[ScanMatchResult, int]:
    points = preprocess_scan(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=angle_increment,
        lidar_translation_m=setup.lidar_translation,
        lidar_yaw_rad=setup.lidar_yaw,
        usable_sector_deg=setup.usable_sector,
        range_min=range_min,
        range_max=range_max,
    )

    if previous_pose is None:
        initial_pose = setup.initial_pose
        alternate_poses = list(setup.initial_seeds)
    else:
        initial_pose = previous_pose
        alternate_poses = ()

    result = match_scan(
        points=points,
        initial_pose=initial_pose,
        walls=setup.walls,
        config=setup.config,
        alternate_initial_poses=alternate_poses,
    )
    return result, len(points)


# Whether a first candidate lies in the start region the prior allows
def _within_prior(setup, pose):
    sigma = setup.config['initial_pose_sigma']
    k = float(setup.config['tracking']['jump_gate_sigma'])
    forward, lateral, heading = setup.arena.pose_to_arena(*pose)
    forward0, _, heading0 = setup.arena.pose_to_arena(*setup.initial_pose)
    low, high = setup.arena.start_lateral_bounds(setup.footprint[1])
    margin = k * float(sigma['lateral_m'])
    return (abs(forward - forward0) <= k * float(sigma['inward_m'])
            and low - margin <= lateral <= high + margin
            and abs(validation.wrap(heading - heading0)) <= math.radians(k * float(sigma['yaw_deg'])))


# Evaluate every check on a matched candidate; enforce only those in `enforce`
def assess(setup, result, state, stamp, ranges, angle_min, angle_increment, range_min,
           range_max, enforce=CHECKS):
    v = setup.config['validation']
    t = setup.config['tracking']
    min_wall = int(setup.config['scan_matching']['min_inliers_per_wall'])
    pose = result.pose
    passed, details = {}, {}

    excess = validation.footprint_excess(pose, setup.footprint, setup.arena.side_length_m / 2.0)
    passed['feasibility'] = excess <= float(v['footprint_tolerance_m'])
    details['footprint_excess_m'] = excess

    ranges_check = validation.classify_returns(
        pose, ranges, angle_min, angle_increment, range_min, range_max,
        setup.lidar_translation, setup.lidar_yaw, setup.usable_sector, setup.walls,
        float(v['range_tolerance_m']), float(v['range_tolerance_per_m']),
        float(v['max_incidence_deg']))
    counts, measured = ranges_check.counts, ranges_check.measured
    passed['range'] = (
        counts['consistent'] >= max(int(v['min_consistent_returns']),
                                    float(v['min_consistent_fraction']) * measured)
        and counts['long'] <= max(int(v['long_return_allowance']),
                                  float(v['max_long_fraction']) * measured))
    details.update({f'returns_{k}': n for k, n in counts.items()})

    per_wall = {name: 0 for name in setup.walls}
    for _, wall, _ in ranges_check.consistent:
        per_wall[wall] += 1
    scaled = validation.information_matrix(pose, ranges_check.consistent,
                                           float(v['information_length_m']))
    eigen = validation.symmetric_eigenvalues(scaled)
    passed['observability'] = (
        validation.independent_walls(per_wall, setup.walls, min_wall)
        and eigen[0] >= float(v['min_information_eigenvalue']))
    details['information_min'] = eigen[0]
    details['information_condition'] = eigen[2] / eigen[0] if eigen[0] > 0 else math.inf
    sigmas = validation.approximate_sigmas(
        validation.information_matrix(pose, ranges_check.consistent),
        float(v['range_sigma_m']))
    if sigmas:
        details['approx_sigma_x_m'], details['approx_sigma_y_m'] = sigmas[0], sigmas[1]
        details['approx_sigma_yaw_deg'] = math.degrees(sigmas[2])

    # Continuity: from the prior until the first acceptance, then from the last accepted pose
    lost = state.lost
    if state.pose is None:
        passed['continuity'] = _within_prior(setup, pose)
    else:
        gap = stamp - state.stamp
        turn_rate = math.radians(float(t['max_turn_rate_deg_per_s']))
        heading_tolerance = math.radians(float(t['heading_tolerance_deg']))
        lost = lost or validation.heading_ambiguous(
            gap, turn_rate, heading_tolerance, float(t['lost_after_s']))
        ok, jump, turn = validation.within_motion_bounds(
            pose, state.pose, gap, float(t['max_speed_m_per_s']), turn_rate,
            float(t['position_tolerance_m']), heading_tolerance)
        passed['continuity'] = ok and not lost
        details.update(gap_s=gap, jump_m=jump, turn_deg=math.degrees(turn))
    details['lost'] = lost

    reason = result.reason if not result.valid else 'ok'
    if result.valid:
        failed = [name for name in CHECKS if name in enforce and not passed[name]]
        if failed:
            reason = 'lost' if 'continuity' in failed and lost else f'{failed[0]} check failed'
    valid = result.valid and all(passed[name] for name in enforce)
    return Assessment(valid=valid, reason=reason, passed=passed, details=details)


# The state after an assessed scan: only an accepted candidate becomes the stored pose
def next_state(state, result, assessment, stamp, enforce=CHECKS):
    if assessment.valid:
        return TrackState(pose=result.pose, stamp=stamp, lost=False)
    if assessment.details['lost'] and 'continuity' in enforce and not state.lost:
        return TrackState(pose=state.pose, stamp=state.stamp, lost=True)
    return state


# One scan: match, assess and return the next state
def track_scan(setup, state, stamp, ranges, angle_min, angle_increment, range_min, range_max,
               enforce=CHECKS):
    result, point_count = localise_scan(setup, state.pose, ranges, angle_min, angle_increment,
                                        range_min, range_max)
    assessment = assess(setup, result, state, stamp, ranges, angle_min, angle_increment,
                        range_min, range_max, enforce)
    return result, point_count, assessment, next_state(state, result, assessment, stamp, enforce)
