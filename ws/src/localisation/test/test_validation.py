# ws/src/localisation/test/test_validation.py

import math

import pytest

from localisation.frames import load_arena_frame
from localisation.validation import (
    CONSISTENT, LONG, MISSING, SHORT, approximate_sigmas, classify_returns, footprint_excess,
    heading_ambiguous, independent_walls, information_matrix, ray_to_walls,
    symmetric_eigenvalues, within_motion_bounds)
from robot_sim.lidar import lidar_world_pose, simulate_ranges


ARENA = load_arena_frame()
WALLS = ARENA.wall_segments()
SEGMENTS = list(WALLS.values())
FOOTPRINT = (0.200, 0.200)
HALF = 1.25
START = (0.0, -1.15, math.pi / 2.0)
OFFSET = (0.020, 0.0)
INC = 2.0 * math.pi / 360


def _scan(pose, extra_segments=()):
    lidar = lidar_world_pose(pose, OFFSET, 0.0)
    return simulate_ranges(lidar, 360, SEGMENTS + list(extra_segments), 8.0)


def _classify(pose, ranges, sector=(-100.0, 100.0)):
    return classify_returns(pose, ranges, -math.pi, INC, 0.12, 8.0, OFFSET, 0.0, sector,
                            WALLS, 0.05, 0.02, 80.0)


# --- physical feasibility ---

@pytest.mark.parametrize('pose, inside', [
    (START, True),                                   # legal contact with the home wall
    ((0.0, 0.0, 0.3), True),
    ((1.15, 1.15, math.pi), True),                   # in a corner, touching two walls
    ((0.0, -1.16, math.pi / 2.0), False),            # 1 cm into the home wall
    ((0.0, -2.4, math.pi / 2.0), False),             # entirely outside
    ((1.20, 0.0, 0.0), False),                       # partly outside
    ((1.12, 0.0, math.pi / 4.0), False),             # inside if square-on, not when rotated
    ((1.10, 0.0, math.pi / 4.0), True),
])
def test_footprint_excess(pose, inside):
    assert (footprint_excess(pose, FOOTPRINT, HALF) <= 1e-9) is inside


def test_footprint_contact_is_zero_excess():
    assert footprint_excess(START, FOOTPRINT, HALF) == pytest.approx(0.0, abs=1e-12)
    assert footprint_excess((0.0, -1.16, math.pi / 2), FOOTPRINT, HALF) == pytest.approx(0.01)


# --- predicted ranges ---

def test_ray_to_walls():
    distance, wall, normal = ray_to_walls((0.0, 0.0), 0.0, WALLS)

    assert distance == pytest.approx(1.25)
    assert abs(normal[0]) == pytest.approx(1.0)
    assert ray_to_walls((0.0, 0.0), math.pi / 4, WALLS)[0] == pytest.approx(1.25 * math.sqrt(2))
    assert ray_to_walls((5.0, 5.0), 0.0, WALLS)[1] is None


# Predicted ranges use the mounting offset: the true pose matches every measured beam
@pytest.mark.parametrize('pose', [START, (0.3, 0.2, 1.0), (-0.9, 0.8, -2.5)])
def test_true_pose_all_consistent(pose):
    check = _classify(pose, _scan(pose))

    assert check.counts[SHORT] == check.counts[LONG] == 0
    assert check.counts[CONSISTENT] == check.measured > 150


def test_mounting_yaw_respected():
    pose = (0.3, 0.2, 1.0)
    lidar = lidar_world_pose(pose, OFFSET, math.radians(30.0))
    ranges = simulate_ranges(lidar, 360, SEGMENTS, 8.0)
    turned = classify_returns(pose, ranges, -math.pi, INC, 0.12, 8.0, OFFSET,
                              math.radians(30.0), (-100.0, 100.0), WALLS, 0.05, 0.02, 80.0)
    ignored = _classify(pose, ranges)

    assert turned.counts[SHORT] == turned.counts[LONG] == 0
    assert ignored.counts[SHORT] + ignored.counts[LONG] > 50


# A box in front of the robot gives short returns, not wall support
def test_foreground_is_short():
    box = [((-0.1, 0.0), (0.1, 0.0)), ((0.1, 0.0), (0.1, 0.2)),
           ((0.1, 0.2), (-0.1, 0.2)), ((-0.1, 0.2), (-0.1, 0.0))]
    check = _classify(START, _scan(START, box))

    assert check.counts[SHORT] > 5
    assert check.counts[LONG] == 0


# A candidate 0.3 m in front of the truth sees the walls behind it as too far away
def test_displaced_candidate_has_long_returns():
    check = _classify((0.0, -0.85, math.pi / 2), _scan((0.0, -0.6, math.pi / 2)))
    behind = _classify((0.0, -0.85, math.pi / 2), _scan((0.0, -1.15, math.pi / 2)))

    assert check.counts[SHORT] > 20
    assert behind.counts[LONG] > 20


def test_missing_returns_are_neutral():
    ranges = _scan(START)
    for i in range(0, 360, 3):
        ranges[i] = 0.0
    ranges[180] = math.nan
    check = _classify(START, ranges)

    assert check.counts[MISSING] > 60
    assert check.counts[SHORT] == check.counts[LONG] == 0


def test_isolated_long_return_counted_once():
    ranges = _scan(START)
    ranges[180] += 1.0
    check = _classify(START, ranges)

    assert check.counts[LONG] == 1


def test_sector_excludes_rear():
    assert 19 <= _classify(START, _scan(START), (-10.0, 10.0)).measured <= 21


# --- observability ---

def test_eigenvalues_match_known_matrix():
    m = [[4.0, 1.0, 0.0], [1.0, 3.0, 1.0], [0.0, 1.0, 2.0]]
    values = symmetric_eigenvalues(m)

    assert sum(values) == pytest.approx(9.0)
    assert values == pytest.approx(sorted([3 - math.sqrt(3), 3.0, 3 + math.sqrt(3)]))
    assert symmetric_eigenvalues([[2, 0, 0], [0, 5, 0], [0, 0, 1]]) == [1, 2, 5]


def test_two_walls_constrain_everything():
    check = _classify(START, _scan(START))
    values = symmetric_eigenvalues(information_matrix(START, check.consistent))
    sigmas = approximate_sigmas(information_matrix(START, check.consistent), 0.01)

    assert values[0] > 10.0
    assert sigmas is not None and max(sigmas[:2]) < 0.01


# Only the side walls: the forward position is unconstrained
def test_parallel_walls_unobservable():
    pose = (0.0, 0.0, math.pi / 2)
    sector = [(-100.0, -70.0), (70.0, 100.0)]
    ranges = _scan(pose)
    consistent = []
    for low, high in sector:
        consistent += _classify(pose, ranges, (low, high)).consistent
    names = {}
    for _, wall, _ in consistent:
        names[wall] = names.get(wall, 0) + 1

    assert symmetric_eigenvalues(information_matrix(pose, consistent))[0] < 1e-6
    assert not independent_walls(names, WALLS, 10)
    assert independent_walls({'left': 10, 'home': 10}, WALLS, 10)


# --- continuity ---

def test_heading_ambiguity_limit():
    rate, tolerance = math.radians(240.0), math.radians(5.0)

    assert not heading_ambiguous(0.08, rate, tolerance, 0.5)
    assert not heading_ambiguous(0.16, rate, tolerance, 0.5)
    assert heading_ambiguous(0.17, rate, tolerance, 0.5)
    assert heading_ambiguous(0.6, math.radians(10.0), tolerance, 0.5)


def test_motion_bounds():
    last = (0.0, 0.0, 0.0)
    ok, jump, turn = within_motion_bounds((0.12, 0.0, 0.3), last, 0.08, 1.0, 4.0, 0.05, 0.1)

    assert ok and jump == pytest.approx(0.12) and turn == pytest.approx(0.3)
    assert not within_motion_bounds((0.2, 0.0, 0.0), last, 0.08, 1.0, 4.0, 0.05, 0.1)[0]
    assert not within_motion_bounds((0.0, 0.0, 0.5), last, 0.08, 1.0, 4.0, 0.05, 0.1)[0]
    assert within_motion_bounds((0.0, 0.0, -3.1), (0.0, 0.0, 3.1), 0.08, 1.0, 1.0, 0.0, 0.1)[0]
