# ws/src/localisation/localisation/tracking.py

"""Per-scan localisation, shared by the ROS node and the offline benchmark.

The node owns the state (the last accepted pose); these functions decide which
initial guesses to use and run preprocessing and matching, so the benchmark
reproduces the node exactly without ROS.
"""

from dataclasses import dataclass

import yaml

from localisation.frames import ArenaFrame, Pose, get_config_path, match_pose
from localisation.scan_matcher import ScanMatchResult, match_scan, preprocess_scan
from localisation.sensors import lidar_mount


@dataclass(frozen=True)
class TrackingSetup:
    walls: dict
    config: dict
    lidar_translation: tuple
    lidar_yaw: float
    usable_sector: tuple
    initial_pose: Pose
    initial_seeds: tuple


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
