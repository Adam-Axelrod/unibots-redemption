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


# --- assessment and state ---

from localisation.scan_matcher import ScanMatchResult  # noqa: E402
from localisation.tracking import CHECKS, TrackState, assess, track_scan  # noqa: E402


def _result(pose, valid=True):
    return ScanMatchResult(pose=pose, rms_error_m=0.01, inlier_count=100,
                           wall_inliers={}, iterations=3, valid=valid, reason='ok')


def _assess(pose, truth=TRUTH, state=TrackState(), stamp=0.0, enforce=CHECKS):
    return assess(SETUP, _result(pose), state, stamp, _ranges(truth), -math.pi,
                  2 * math.pi / 360, 0.12, 8.0, enforce)


def test_truth_passes_every_check():
    a = _assess(TRUTH)

    assert a.valid and a.reason == 'ok'
    assert all(a.passed.values())
    assert a.details['approx_sigma_x_m'] < 0.01


# A candidate behind the home wall fails feasibility and range consistency
def test_infeasible_candidate():
    a = _assess((-0.20, -1.40, math.radians(90.0)))

    assert not a.valid and a.reason == 'feasibility check failed'
    assert not a.passed['feasibility'] and not a.passed['range']


# Enforcing nothing reproduces the matcher's decision; the checks are still reported
def test_enforce_subset():
    a = _assess((-0.20, -1.40, math.radians(90.0)), enforce=())

    assert a.valid and not a.passed['feasibility']


# The first acceptance must lie in the start region the prior allows
def test_prior_gate():
    turned = (TRUTH[0], TRUTH[1], TRUTH[2] + math.radians(20.0))

    assert _assess(TRUTH).passed['continuity']
    assert not _assess(turned, truth=turned).passed['continuity']
    assert _assess(turned, truth=turned).passed['range']


def test_motion_bounds_from_last_pose():
    last = TrackState(pose=TRUTH, stamp=0.0)
    near = (TRUTH[0] + 0.05, TRUTH[1] + 0.05, TRUTH[2])
    far = (TRUTH[0] + 0.40, TRUTH[1] + 0.10, TRUTH[2])

    assert _assess(near, truth=near, state=last, stamp=0.08).passed['continuity']
    a = _assess(far, truth=far, state=last, stamp=0.08)
    assert not a.passed['continuity'] and not a.details['lost']


# Too long since the last acceptance: lost, and lost stays lost even with a perfect scan
def test_lost_state_is_permanent():
    state = TrackState(pose=TRUTH, stamp=0.0)
    ranges = _ranges(TRUTH)
    for stamp in (0.08, 0.16):
        _, _, a, state = track_scan(SETUP, state, stamp, ranges, -math.pi, 2 * math.pi / 360,
                                    0.12, 8.0)
        assert a.valid and state.stamp == stamp

    _, _, a, state = track_scan(SETUP, state, 0.40, ranges, -math.pi, 2 * math.pi / 360,
                                0.12, 8.0)
    assert not a.valid and a.reason == 'lost' and state.lost
    assert state.stamp == 0.16

    _, _, a, state = track_scan(SETUP, state, 0.48, ranges, -math.pi, 2 * math.pi / 360,
                                0.12, 8.0)
    assert not a.valid and state.lost


# Without the continuity check enforced, the same gap does not make the state lost
def test_lost_only_when_continuity_enforced():
    state = TrackState(pose=TRUTH, stamp=0.0)
    _, _, a, state = track_scan(SETUP, state, 0.40, _ranges(TRUTH), -math.pi,
                                2 * math.pi / 360, 0.12, 8.0, enforce=CHECKS[:3])

    assert a.valid and not state.lost and a.details['lost']


# A rejected candidate never replaces the stored pose
def test_rejected_candidate_not_stored():
    state = TrackState(pose=TRUTH, stamp=0.0)
    _, _, a, after = track_scan(SETUP, state, 0.08, [0.0] * 360, -math.pi,
                                2 * math.pi / 360, 0.12, 8.0)

    assert not a.valid and after == state
