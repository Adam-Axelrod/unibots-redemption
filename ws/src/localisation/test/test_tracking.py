# ws/src/localisation/test/test_tracking.py

import math

import pytest

from localisation.frames import load_arena_frame, load_match_config
from localisation.scan_matcher import match_scan, preprocess_scan
from localisation.sensors import load_sensor_config
from localisation.tracking import load_localisation_config, localise_scan, tracking_setup
from robot_sim.lidar import lidar_world_pose, simulate_ranges


ARENA = load_arena_frame()
SETUP = tracking_setup(ARENA, load_sensor_config(), load_localisation_config(),
                       load_match_config())
TRUTH = (-0.20, -1.15, math.radians(90.0))


def _ranges(pose):
    lidar = lidar_world_pose(pose, SETUP.lidar_translation[:2], SETUP.lidar_yaw)
    return simulate_ranges(lidar, 360, list(SETUP.walls.values()), 8.0)


def _localise(previous):
    return localise_scan(SETUP, previous, _ranges(TRUTH), -math.pi,
                         2 * math.pi / 360, 0.12, 8.0)


def test_setup_from_configuration():
    assert SETUP.initial_pose == pytest.approx((0.0, -1.15, math.pi / 2.0))
    assert len(SETUP.initial_seeds) == 4
    assert SETUP.walls == ARENA.wall_segments()


# The shared path gives exactly what preprocessing and matching give when called directly
@pytest.mark.parametrize('previous', [None, (-0.18, -1.14, math.radians(91.0))])
def test_same_result_as_direct_matching(previous):
    points = preprocess_scan(_ranges(TRUTH), -math.pi, 2 * math.pi / 360,
                             SETUP.lidar_translation, SETUP.lidar_yaw, SETUP.usable_sector,
                             0.12, 8.0)
    seeds = list(SETUP.initial_seeds) if previous is None else ()
    direct = match_scan(points, previous or SETUP.initial_pose, SETUP.walls, SETUP.config,
                        seeds)

    result, count = _localise(previous)

    assert result == direct
    assert count == len(points)
    assert result.valid
    assert result.pose == pytest.approx(TRUTH, abs=1e-6)


def test_missing_scan_is_invalid():
    result, count = localise_scan(SETUP, None, [0.0] * 360, -math.pi, 2 * math.pi / 360,
                                  0.12, 8.0)

    assert count == 0 and not result.valid
