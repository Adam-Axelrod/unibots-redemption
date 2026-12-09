import math

import pytest

from localisation.frames import ArenaFrame, load_arena_frame, load_match_config, match_pose
from localisation.sensors import load_sensor_config
from robot_control.waypoints import (
    build_route,
    check_route,
    home_pose,
    plan_legs,
    pose_clearance,
    translation_ok,
    turn_clearance,
)


ARENA = load_arena_frame()
MATCH = load_match_config()
FOOTPRINT = tuple(load_sensor_config()['robot']['footprint_m'])
REALIGN = math.radians(10.0)
MIN_CLEARANCE = 0.08


def _match(start=(0.0, 0.0, 0.0), end=(0.0, 0.0, 0.0)):
    keys = ('inward_offset_m', 'lateral_offset_m', 'yaw_deg')
    return {'start': dict(zip(keys, start)), 'end': dict(zip(keys, end))}


# The configured circuit matches the planned table, to the millimetre
def test_configured_circuit():
    route = build_route(ARENA, FOOTPRINT, MATCH)
    expected = [
        ('start', 0.0, -1.15), ('staging', 0.0, -0.95),
        ('corner1', -0.95, -0.95), ('corner2', -0.95, 0.95),
        ('corner3', 0.95, 0.95), ('corner4', 0.95, -0.95),
        ('return_staging', 0.0, -0.75), ('home_stop', 0.0, -1.05),
    ]

    assert [(w.name, round(w.x, 3), round(w.y, 3)) for w in route] == \
        [(n, pytest.approx(x, abs=1e-3), pytest.approx(y, abs=1e-3)) for n, x, y in expected]
    assert route[0].yaw == pytest.approx(math.pi / 2.0)
    assert all(w.yaw is None for w in route[1:])


# The safe home stop is the configured end pose, moved inward
def test_home_stop_from_end_pose():
    match = _match(end=(0.0, 0.2, 0.0))
    route = build_route(ARENA, FOOTPRINT, match, home_stop_inset_m=0.10)
    end = home_pose(ARENA, FOOTPRINT, match)
    forward, left, _ = ARENA.pose_to_arena(*end)
    stop = route[-1]

    assert stop.name == 'home_stop'
    assert ARENA.map_to_arena(stop.x, stop.y) == pytest.approx((forward + 0.10, left))
    assert ARENA.map_to_arena(route[-2].x, route[-2].y)[1] == pytest.approx(left)


# Staging is straight inward of the start, wherever the start is along the wall
@pytest.mark.parametrize('lateral', [-0.28, 0.0, 0.28])
def test_staging_follows_start(lateral):
    route = build_route(ARENA, FOOTPRINT, _match(start=(0.0, lateral, 0.0)))
    start = ARENA.map_to_arena(route[0].x, route[0].y)
    staging = ARENA.map_to_arena(route[1].x, route[1].y)

    assert staging[1] == pytest.approx(start[1])
    assert staging[0] > start[0]


# Any arena convention gives the same route in arena coordinates, and the same clearances
@pytest.mark.parametrize('axis', ['x', 'y'])
@pytest.mark.parametrize('sign', [1, -1])
def test_route_follows_arena_convention(axis, sign):
    arena = ArenaFrame('map', axis, sign, ARENA.side_length_m, ARENA.guide_separation_m)
    reference = build_route(ARENA, FOOTPRINT, MATCH)
    route = build_route(arena, FOOTPRINT, MATCH)

    for a, b in zip(route, reference):
        assert arena.map_to_arena(a.x, a.y) == pytest.approx(ARENA.map_to_arena(b.x, b.y))
    first = [c for _, c, _, _ in check_route(reference, ARENA, FOOTPRINT, MIN_CLEARANCE, REALIGN)]
    second = [c for _, c, _, _ in check_route(route, arena, FOOTPRINT, MIN_CLEARANCE, REALIGN)]
    assert second == pytest.approx(first)


# Every leg of both routes is clear; the departure from the wall is allowed
@pytest.mark.parametrize('route_name', ['circuit', 'turn_test'])
def test_routes_are_clear(route_name):
    route = build_route(ARENA, FOOTPRINT, MATCH, route=route_name)
    report = check_route(route, ARENA, FOOTPRINT, MIN_CLEARANCE, REALIGN)

    assert all(ok for _, _, ok, _ in report), [r for r in report if not r[2]]
    first = report[0][0]
    assert (first.kind, first.waypoint) == ('drive', 'staging')
    assert report[0][1] == pytest.approx(0.0, abs=1e-9)


# Strategy B turns at the corners and at return staging, never at the start
def test_circuit_legs():
    legs = plan_legs(build_route(ARENA, FOOTPRINT, MATCH), REALIGN)
    kinds = [(leg.kind, leg.waypoint) for leg in legs]

    assert kinds[0] == ('drive', 'staging')
    assert ('turn', 'corner1') in kinds and ('turn', 'home_stop') in kinds
    for leg in legs:
        if leg.kind == 'drive':
            assert leg.start[2] == leg.end[2]
        else:
            assert leg.start[:2] == leg.end[:2]
    assert legs[-1].kind == 'drive' and legs[-1].waypoint == 'home_stop'


# The turn test turns only at staging, 0.30 m from the wall
def test_turn_test_route():
    route = build_route(ARENA, FOOTPRINT, MATCH, route='turn_test')
    legs = plan_legs(route, REALIGN)

    assert [w.name for w in route] == ['start', 'staging', 'staging_left', 'staging_back']
    assert [leg.kind for leg in legs] == ['drive', 'turn', 'turn']
    assert turn_clearance(legs[1].start[:2], ARENA, FOOTPRINT) == pytest.approx(
        0.30 - math.hypot(0.2, 0.2) / 2.0)


# A start heading too far off the bearing to staging needs a turn at the wall: refused
def test_turn_at_start_refused():
    route = build_route(ARENA, FOOTPRINT, _match(start=(0.05, 0.0, 20.0)))
    report = check_route(route, ARENA, FOOTPRINT, MIN_CLEARANCE, REALIGN)

    assert report[0][0].kind == 'turn'
    assert not report[0][2]


# Moving towards a wall that is already close, or ending too close, is refused
def test_translation_rules():
    start = match_pose(ARENA, FOOTPRINT[0], MATCH, 'start')
    x, y, yaw = start
    fx, fy = ARENA.forward_vector

    assert translation_ok(start, (x + 0.2 * fx, y + 0.2 * fy), ARENA, FOOTPRINT, MIN_CLEARANCE)[0]
    assert not translation_ok(start, (x + 0.2 * fy, y - 0.2 * fx), ARENA, FOOTPRINT, MIN_CLEARANCE)[0]
    assert not translation_ok(start, (x - 0.01 * fx, y - 0.01 * fy), ARENA, FOOTPRINT, MIN_CLEARANCE)[0]
    near = (x + 0.05 * fx, y + 0.05 * fy, yaw)
    assert not translation_ok(near, (x, y), ARENA, FOOTPRINT, MIN_CLEARANCE)[0]


# The closed-form clearances agree with the simulator's swept collision check
def test_clearance_matches_simulator_collision():
    from robot_sim.collision import collides_with_segments, motion_collides

    walls = list(ARENA.wall_segments().values())
    route = build_route(ARENA, FOOTPRINT, MATCH)
    for leg in plan_legs(route, REALIGN):
        assert not motion_collides(leg.start, leg.end, FOOTPRINT, walls)

    # Just inside a corner the closed form and the collision check flip together
    for clearance in (0.01, -0.01):
        pose = (0.0, -1.25 + 0.1 + clearance, math.pi / 2.0)
        assert pose_clearance(pose, ARENA, FOOTPRINT) == pytest.approx(clearance)
        assert collides_with_segments(pose, FOOTPRINT, walls) == (clearance < 0)
    # A full turn where turn_clearance is just positive does not collide
    centre = (0.0, -1.25 + math.hypot(0.1, 0.1) + 0.005)
    assert turn_clearance(centre, ARENA, FOOTPRINT) == pytest.approx(0.005)
    assert not motion_collides((*centre, 0.0), (*centre, math.pi * 0.999), FOOTPRINT, walls)


@pytest.mark.parametrize('kwargs', [
    {'route': 'figure_eight'},
    {'inset_m': 0.0},
    {'inset_m': 1.3},
    {'home_stop_inset_m': -0.1},
    {'stop_after': 'nowhere'},
])
def test_invalid_route_arguments(kwargs):
    with pytest.raises(ValueError):
        build_route(ARENA, FOOTPRINT, MATCH, **kwargs)


# stop_after truncates the route, including to the start alone for stationary observation
def test_stop_after():
    assert [w.name for w in build_route(ARENA, FOOTPRINT, MATCH, stop_after='start')] == ['start']
    assert build_route(ARENA, FOOTPRINT, MATCH, stop_after='corner1')[-1].name == 'corner1'
