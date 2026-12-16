# ws/src/robot_sim/test/test_dynamics.py

import math
import random

import pytest

from localisation.frames import load_arena_frame
from robot_sim import world as world_lib
from robot_sim.collision import (
    collides_with_segments, footprint_within_bounds, rectangles_overlap)
from robot_sim.dynamics import (
    Opponent, OpponentConfig, arena_bounds, integrate_pose, opponent_segments,
    pose_is_clear, spawn_opponents, step_opponents, wall_pose)
from robot_sim.lidar import lidar_world_pose, simulate_ranges


ARENA = load_arena_frame()
WALLS = world_lib.load('competition_arena')['segments']
BOUNDS = arena_bounds(ARENA)
START = world_lib.load('competition_arena')['start']
FOOTPRINT = (0.200, 0.200)
OURS = [(START, FOOTPRINT)]


def _poses(opponents):
    return [o.pose for o in opponents]


# Every body inside the arena, clear of the walls and of every other body
def _assert_valid(opponents, fixed=OURS):
    bodies = list(fixed) + [(o.pose, FOOTPRINT) for o in opponents]
    for i, (pose, footprint) in enumerate(bodies):
        assert footprint_within_bounds(pose, footprint, BOUNDS)
        assert not collides_with_segments(pose, footprint, WALLS)
        for other_pose, other_footprint in bodies[i + 1:]:
            assert not rectangles_overlap(pose, footprint, other_pose, other_footprint)


def _run(config, steps, dt=0.01, fixed=OURS, check=False):
    opponents = spawn_opponents(config, ARENA, WALLS, fixed)
    history = [_poses(opponents)]
    for _ in range(steps):
        step_opponents(opponents, dt, config, WALLS, BOUNDS, fixed)
        history.append(_poses(opponents))
        if check:
            _assert_valid(opponents, fixed)
    return opponents, history


# --- spawning ---

def test_wall_pose_matches_our_start():
    assert wall_pose(ARENA, 0, 0.0, FOOTPRINT[0]) == pytest.approx(START)


@pytest.mark.parametrize('seed', range(5))
def test_spawn_at_other_walls(seed):
    opponents = spawn_opponents(OpponentConfig(count=3, seed=seed), ARENA, WALLS, OURS)
    _, limit = ARENA.start_lateral_bounds(FOOTPRINT[1])

    _assert_valid(opponents)
    for opponent, turns in zip(opponents, (2, 1, 3)):
        forward, left, heading = ARENA.pose_to_arena(*opponent.pose)
        turn = turns * math.pi / 2.0
        # Rotated back by the wall's quarter turns, it is a legal home-wall start
        c, s = math.cos(-turn), math.sin(-turn)
        assert c * forward - s * left == pytest.approx(-1.15)
        assert abs(s * forward + c * left) <= limit + 1e-9
        assert math.cos(heading - turn) == pytest.approx(1.0)


def test_spawn_reproducible_and_seeded():
    first = _poses(spawn_opponents(OpponentConfig(count=3, seed=4), ARENA, WALLS))

    assert first == _poses(spawn_opponents(OpponentConfig(count=3, seed=4), ARENA, WALLS))
    assert first != _poses(spawn_opponents(OpponentConfig(count=3, seed=5), ARENA, WALLS))


# Each opponent has its own streams, so adding opponents leaves earlier ones in place
def test_spawn_count_prefix():
    one = spawn_opponents(OpponentConfig(count=1, seed=2), ARENA, WALLS)
    three = spawn_opponents(OpponentConfig(count=3, seed=2), ARENA, WALLS)

    assert one[0].pose == three[0].pose


# Our robot at either lateral extreme never shares space with a spawned opponent
@pytest.mark.parametrize('lateral', [-0.28, 0.28])
def test_spawn_clear_of_offset_start(lateral):
    ours = [(wall_pose(ARENA, 0, lateral, FOOTPRINT[0]), FOOTPRINT)]
    for seed in range(20):
        _assert_valid(spawn_opponents(OpponentConfig(count=3, seed=seed), ARENA, WALLS, ours),
                      ours)


def test_spawn_impossible():
    blocker = [((0.0, 1.0, 0.0), (2.5, 0.5))]

    with pytest.raises(ValueError):
        spawn_opponents(OpponentConfig(count=1, spawn_attempts=5), ARENA, WALLS, blocker)


def test_zero_opponents():
    opponents = spawn_opponents(OpponentConfig(), ARENA, WALLS, OURS)
    step_opponents(opponents, 0.01, OpponentConfig(), WALLS, BOUNDS, OURS)

    assert opponents == []
    assert opponent_segments(opponents, FOOTPRINT) == []


@pytest.mark.parametrize('fields', [
    {'count': 4}, {'count': -1}, {'count': True}, {'max_speed_m_s': -1.0},
    {'max_turn_rad_s': math.inf}, {'hold_s': (0.0, 1.0)}, {'hold_s': (2.0, 1.0)},
    {'footprint_m': (0.2, 0.0)}, {'spawn_attempts': 0},
])
def test_invalid_config(fields):
    with pytest.raises(ValueError):
        OpponentConfig(**fields)


# --- motion ---

def test_identical_trajectories_for_identical_seeds():
    config = OpponentConfig(count=3, seed=7)

    assert _run(config, 1500)[1] == _run(config, 1500)[1]
    assert _run(config, 1500)[1] != _run(OpponentConfig(count=3, seed=8), 1500)[1]


# Opponent motion uses only its own streams: the global and other generators are untouched
def test_motion_independent_of_other_generators():
    config = OpponentConfig(count=3, seed=3)
    random.seed(1)
    reference = _run(config, 300)[1]
    random.seed(2)
    random.random()

    assert _run(config, 300)[1] == reference


@pytest.mark.parametrize('seed', range(4))
def test_fast_random_motion_stays_valid(seed):
    config = OpponentConfig(count=3, seed=seed, max_speed_m_s=1.5,
                            max_turn_rad_s=2 * math.pi, hold_s=(0.2, 1.0))
    opponents, history = _run(config, 3000, check=True)

    moved = [math.hypot(h[0] - history[0][i][0], h[1] - history[0][i][1])
             for i, h in enumerate(history[-1])]
    assert min(moved) > 0.1
    for before, after in zip(history, history[1:]):
        for (x0, y0, _), (x1, y1, _) in zip(before, after):
            assert math.hypot(x1 - x0, y1 - y0) <= 1.5 * 0.01 + 1e-12


# Our robot in the middle of the arena is avoided like any other body
def test_robot_in_open_space_avoided():
    ours = [((0.0, 0.0, 0.3), FOOTPRINT)]
    config = OpponentConfig(count=3, seed=11, max_speed_m_s=1.0, hold_s=(1.0, 3.0))

    _run(config, 3000, fixed=ours, check=True)


def test_static_opponents_never_move():
    config = OpponentConfig(count=3, seed=1, max_speed_m_s=0.0, max_turn_rad_s=0.0)
    opponents, history = _run(config, 500)

    assert all(poses == history[0] for poses in history)
    assert not any(o.blocked for o in opponents)


def _held(pose, command):
    return Opponent(pose, random.Random(0), command=command, hold_left_s=1e9)


# Head on at 10 m/s: half a metre per step, more than a body length, and still no overlap
def test_high_speed_head_on():
    config = OpponentConfig(count=2)
    a = _held((-0.8, 0.0, 0.0), (10.0, 0.0, 0.0))
    b = _held((0.8, 0.0, math.pi), (10.0, 0.0, 0.0))

    for _ in range(20):
        a.command, a.hold_left_s = (10.0, 0.0, 0.0), 1e9
        b.command, b.hold_left_s = (10.0, 0.0, 0.0), 1e9
        step_opponents([a, b], 0.05, config, WALLS, BOUNDS)
        _assert_valid([a, b], fixed=[])
        assert a.pose[0] < b.pose[0]

    assert a.blocked and b.blocked


# Crossing a stationary body at 8 m/s cannot tunnel through it
def test_high_speed_crossing():
    config = OpponentConfig(count=2)
    mover = _held((-1.0, 0.05, 0.0), (8.0, 0.0, 0.0))
    still = _held((0.0, 0.0, 0.7), (0.0, 0.0, 0.0))

    for _ in range(20):
        mover.command, mover.hold_left_s = (8.0, 0.0, 0.0), 1e9
        step_opponents([mover, still], 0.05, config, WALLS, BOUNDS)
        _assert_valid([mover, still], fixed=[])
        assert mover.pose[0] < still.pose[0]

    assert mover.blocked
    assert still.pose == (0.0, 0.0, 0.7)


# A blocked opponent stays put and draws a new movement on its next step
def test_blocked_draws_new_command():
    config = OpponentConfig(count=1)
    opponent = _held(wall_pose(ARENA, 2, 0.0, FOOTPRINT[0]), (-0.5, 0.0, 0.0))
    before = opponent.pose

    step_opponents([opponent], 0.01, config, WALLS, BOUNDS)
    assert opponent.blocked and opponent.pose == before and opponent.hold_left_s == 0.0

    step_opponents([opponent], 0.01, config, WALLS, BOUNDS)
    assert opponent.command != (-0.5, 0.0, 0.0)


def test_commands_bounded():
    config = OpponentConfig(count=3, seed=5, max_speed_m_s=0.4, max_turn_rad_s=1.2)
    opponents = spawn_opponents(config, ARENA, WALLS, OURS)
    for _ in range(2000):
        step_opponents(opponents, 0.01, config, WALLS, BOUNDS, OURS)
        for o in opponents:
            vx, vy, wz = o.command
            assert math.hypot(vx, vy) <= 0.4 + 1e-12
            assert abs(wz) <= 1.2 + 1e-12
            assert o.hold_left_s <= config.hold_s[1]


def test_integrate_pose():
    x, y, yaw = integrate_pose((1.0, 2.0, math.pi / 2.0), 0.5, 0.2, 1.0, 0.1)

    assert (x, y) == pytest.approx((1.0 - 0.02, 2.0 + 0.05))
    assert yaw == pytest.approx(math.pi / 2.0 + 0.1)


# --- LiDAR occlusion ---

def _scan(opponent_poses, beams=360):
    opponents = [_held(p, (0.0, 0.0, 0.0)) for p in opponent_poses]
    lidar = lidar_world_pose(START, (0.020, 0.0), 0.0)
    return simulate_ranges(lidar, beams, WALLS + opponent_segments(opponents, FOOTPRINT), 8.0)


def test_opponent_occludes_wall():
    ahead = wall_pose(ARENA, 2, 0.0, FOOTPRINT[0])
    walls_only, occluded = _scan([]), _scan([ahead])
    forward = 180

    assert walls_only[forward] == pytest.approx(1.25 + 1.13)
    assert occluded[forward] == pytest.approx(1.05 + 1.13)
    # Beams that miss the opponent still reach the wall
    assert occluded[forward + 45] == pytest.approx(walls_only[forward + 45])


# The nearer of two opponents in line hides the further one
def test_nearest_opponent_wins():
    near, far = (0.0, -0.2, 0.0), (0.0, 0.6, 0.4)

    assert _scan([far, near])[180] == pytest.approx(-0.3 + 1.13)
    assert _scan([far])[180] < _scan([])[180]


# A beam through the gap between two opponents reaches the wall
def test_beam_through_gap():
    left, right = (-0.15, 0.0, 0.0), (0.15, 0.0, 0.0)

    assert _scan([left, right])[180] == pytest.approx(_scan([])[180])
    assert _scan([left, right])[180 + 5] < _scan([])[180 + 5]


def test_pose_is_clear():
    assert pose_is_clear((0.0, 0.0, 0.0), FOOTPRINT, WALLS, BOUNDS, OURS)
    assert not pose_is_clear(START, FOOTPRINT, WALLS, BOUNDS, OURS)
    assert not pose_is_clear((1.2, 0.0, 0.0), FOOTPRINT, WALLS, BOUNDS, [])
