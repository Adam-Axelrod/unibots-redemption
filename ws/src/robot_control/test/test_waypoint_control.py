import math

import pytest

from localisation.frames import load_arena_frame, load_match_config
from localisation.sensors import lidar_mount, load_sensor_config
from robot_control.waypoint_control import (
    ZERO,
    Context,
    Inputs,
    Params,
    State,
    body_velocity,
    rotation_guard,
    scan_view,
    step,
    stopping_distance,
    summary,
    translation_guard,
    turn_rate,
)
from robot_control.waypoints import build_route, home_pose
from robot_sim.lidar import lidar_world_pose, simulate_ranges


ARENA = load_arena_frame()
MATCH = load_match_config()
SENSORS = load_sensor_config()
FOOTPRINT = tuple(SENSORS['robot']['footprint_m'])
(MX, MY, _), (_, _, MYAW) = lidar_mount(SENSORS)
WALLS = list(ARENA.wall_segments().values())
TICK = 0.05
SCAN_PERIOD = 0.08


def _scan(pose, extra_segments=(), drop=()):
    lidar = lidar_world_pose(pose, (MX, MY), MYAW)
    ranges = simulate_ranges(lidar, 360, WALLS + list(extra_segments), 8.0)
    ranges = [0.0 if (r >= 8.0 or i in drop) else r for i, r in enumerate(ranges)]
    return scan_view(ranges, -math.pi, math.radians(1.0), 0.12, 8.0, (MX, MY), MYAW)


def _context(route='circuit', motion=True, stop_after='', **params):
    p = Params(**params)
    return Context(build_route(ARENA, FOOTPRINT, MATCH, route=route, stop_after=stop_after),
                   ARENA, FOOTPRINT, p, motion, home_pose(ARENA, FOOTPRINT, MATCH))


class World:
    """A perfect robot and estimator: commands move it, pose and scan arrive at 12.5 Hz."""

    def __init__(self, ctx, pose=None):
        self.ctx = ctx
        self.state = State()
        start = ctx.route[0]
        self.pose = pose or (start.x, start.y, start.yaw)
        self.now = 0.0
        self.next_scan = 0.0
        self.inp = Inputs(now=0.0)
        self.commands, self.events = [], []
        self.obey = True
        self.push = False            # dry run: move the robot as if pushed along the plan
        self.obstacles = []

    def publish(self):
        self.inp.pose = self.pose
        self.inp.pose_rx = self.now
        self.inp.pose_seq += 1
        self.inp.pose_stamp = self.now
        self.inp.valid, self.inp.valid_rx = True, self.now
        self.inp.scan, self.inp.scan_rx = _scan(self.pose, self.obstacles), self.now

    def run(self, seconds, until=None, sensors=True):
        end = self.now + seconds
        while self.now < end:
            if sensors and self.now >= self.next_scan:
                self.publish()
                self.next_scan += SCAN_PERIOD
            self.inp.now = self.now
            cmd, events = step(self.state, self.inp, self.ctx)
            self.commands.append(cmd)
            self.events += events
            move = self.state.intended if self.push else cmd
            if self.obey:
                x, y, yaw = self.pose
                c, s = math.cos(yaw), math.sin(yaw)
                self.pose = (x + (c * move[0] - s * move[1]) * TICK,
                             y + (s * move[0] + c * move[1]) * TICK,
                             yaw + move[2] * TICK)
            self.now += TICK
            if until and until(self):
                break
        return self


def _assert_latched(world, seconds=2.0):
    phase = world.state.phase
    world.run(seconds)
    assert world.state.phase == phase
    assert all(c == ZERO for c in world.commands[-int(seconds / TICK):])


# ------------------------------------------------------------- pure maths

@pytest.mark.parametrize('yaw', [0.0, math.pi / 2.0, -3.0 * math.pi / 4.0])
def test_body_velocity_points_at_target(yaw):
    p = Params()
    vx, vy = body_velocity((1.0, 1.0), (0.0, 0.0, yaw), p.max_speed, 1.0, p)
    world = (math.cos(yaw) * vx - math.sin(yaw) * vy, math.sin(yaw) * vx + math.cos(yaw) * vy)

    assert math.hypot(vx, vy) == pytest.approx(p.max_speed)
    assert math.atan2(world[1], world[0]) == pytest.approx(math.pi / 4.0)


def test_body_velocity_limits():
    p = Params()
    assert math.hypot(*body_velocity((0.02, 0.0), (0.0, 0.0, 0.0), 1.0, 1.0, p)) == \
        pytest.approx(p.kp * 0.02)
    assert math.hypot(*body_velocity((1.0, 0.0), (0.0, 0.0, 0.0), 0.0, TICK, p)) == \
        pytest.approx(p.max_accel * TICK)
    # No speed floor by default; with one, slow approaches are lifted to it
    assert body_velocity((0.01, 0.0), (0.0, 0.0, 0.0), 1.0, 1.0, p)[0] < 0.01
    floored = Params(min_speed=0.05)
    assert body_velocity((0.01, 0.0), (0.0, 0.0, 0.0), 1.0, 1.0, floored)[0] == pytest.approx(0.05)


def test_turn_rate_wraps_and_limits():
    p = Params()
    assert turn_rate(math.radians(-170), math.radians(170), p.max_turn, 1.0, p) > 0.0
    assert abs(turn_rate(math.pi / 2.0, 0.0, p.max_turn, 1.0, p)) == pytest.approx(p.max_turn)
    assert abs(turn_rate(math.pi / 2.0, 0.0, 0.0, TICK, p)) == pytest.approx(p.max_turn_accel * TICK)
    assert turn_rate(0.01, 0.0, 1.0, 1.0, p) == pytest.approx(0.01)


def test_stopping_distance_grows_with_speed_and_age():
    p = Params()
    assert stopping_distance(0.0, 0.0, p) == pytest.approx(p.brake_margin_m)
    assert stopping_distance(0.1, 0.1, p) > stopping_distance(0.1, 0.0, p) > stopping_distance(0.05, 0.0, p)


def test_scan_view_status():
    view = scan_view([1.0, 0.0, 0.05, 8.0, math.inf], -math.pi, math.pi / 2.0, 0.12, 8.0,
                     (0.02, 0.0), 0.0)

    assert view.status == ['hit', 'none', 'near', 'none', 'none']
    assert view.angles[2] == pytest.approx(0.0)
    assert view.points() == [pytest.approx((0.02 - 1.0, 0.0))]


# ------------------------------------------------------------------ guards

STAGING = (0.0, -0.95, math.pi / 2.0)


def test_translation_guard_clear_forward():
    ok, reason = translation_guard(_scan(STAGING), (1.0, 0.0), 0.12, FOOTPRINT, Params())
    assert ok, reason


def _box(x, y, half=0.05):
    return [((x - half, y - half), (x + half, y - half)), ((x + half, y - half), (x + half, y + half)),
            ((x + half, y + half), (x - half, y + half)), ((x - half, y + half), (x - half, y - half))]


# A box 5 cm beyond the front edge blocks; the same box off to the side does not
def test_translation_guard_obstacles():
    p = Params()
    ahead = _scan(STAGING, _box(0.0, -0.95 + 0.10 + 0.05 + 0.05))
    beside = _scan(STAGING, _box(0.35, -0.95 + 0.15))

    assert translation_guard(ahead, (1.0, 0.0), 0.12, FOOTPRINT, p) == (False, 'obstacle in the path')
    assert translation_guard(beside, (1.0, 0.0), 0.12, FOOTPRINT, p)[0]


def test_translation_guard_near_return_blocks():
    view = _scan(STAGING)
    view.status[180] = 'near'
    assert not translation_guard(view, (1.0, 0.0), 0.12, FOOTPRINT, Params())[0]


# Contiguous missing returns across the path fail even when the overall fraction is small
def test_translation_guard_gaps():
    p = Params()
    gap = _scan(STAGING, drop=range(178, 184))
    scattered = _scan(STAGING, drop=range(130, 230, 20))
    heavy = _scan(STAGING, drop=range(130, 230, 3))

    assert 'gap' in translation_guard(gap, (1.0, 0.0), 0.12, FOOTPRINT, p)[1]
    assert translation_guard(scattered, (1.0, 0.0), 0.12, FOOTPRINT, p)[0]
    assert 'no return' in translation_guard(heavy, (1.0, 0.0), 0.12, FOOTPRINT, p)[1]


# Reversing and strafing sweep where the lidar cannot see: refused
@pytest.mark.parametrize('direction', [(-1.0, 0.0), (0.0, 1.0)])
def test_translation_guard_blind_directions(direction):
    ok, reason = translation_guard(_scan(STAGING), direction, 0.12, FOOTPRINT, Params())
    assert not ok and 'outside the protected' in reason


def test_rotation_guard():
    p = Params()
    assert rotation_guard(_scan(STAGING), FOOTPRINT, p)[0]
    near = _scan(STAGING, _box(0.0, -0.95 + 0.16, 0.02))
    assert rotation_guard(near, FOOTPRINT, p) == (False, 'obstacle in the path')


# ----------------------------------------------------------- whole routes

def test_full_circuit_completes():
    ctx = _context()
    world = World(ctx).run(200.0, until=lambda w: w.state.phase == 'COMPLETE')

    assert world.state.phase == 'COMPLETE', world.state.reason
    names = [r['name'] for r in world.state.results if r['outcome'] == 'settled']
    assert names == [w.name for w in ctx.route[1:]]
    for r in world.state.results:
        x, y, _ = r['estimate']
        assert math.hypot(x - r['target'][0], y - r['target'][1]) <= ctx.params.pos_tolerance
    # Never translating and turning at once, never faster than the limits
    for vx, vy, wz in world.commands:
        assert math.hypot(vx, vy) <= ctx.params.max_speed + 1e-9
        assert abs(wz) <= ctx.params.max_turn + 1e-9
        assert wz == 0.0 or (vx == 0.0 and vy == 0.0)
    out = summary(world.state, ctx)
    assert out['home_stop_reached'] and not out['end_pose_reached']
    assert out['end_pose_offset_m'] == pytest.approx(0.10, abs=0.04)
    # Square to the wall within the alignment tolerance plus the approach bearing (about 12 deg)
    assert out['end_pose_heading_offset_deg'] == pytest.approx(180.0, abs=12.0)
    _assert_latched(world)


def test_turn_test_settles_rotation_waypoints():
    ctx = _context(route='turn_test')
    world = World(ctx).run(80.0, until=lambda w: w.state.phase == 'COMPLETE')

    assert world.state.phase == 'COMPLETE', world.state.reason
    for r, w in zip(world.state.results, ctx.route[1:]):
        if w.yaw is not None:
            assert abs(math.remainder(r['estimate'][2] - w.yaw, 2 * math.pi)) <= math.radians(4.0)


def test_stationary_observation_never_moves():
    ctx = _context(stop_after='start')
    world = World(ctx).run(5.0)

    assert world.state.phase == 'READY'
    assert all(c == ZERO for c in world.commands)


# ------------------------------------------------------------------ readiness

# Readiness counts distinct poses, not ticks
def test_readiness_counts_pose_updates():
    ctx = _context()
    world = World(ctx)
    world.publish()
    for i in range(40):
        world.inp.now = world.now = i * TICK
        world.inp.pose_rx = world.inp.valid_rx = world.inp.scan_rx = world.now
        step(world.state, world.inp, ctx)

    assert world.state.phase == 'WAITING'
    assert len(world.state.ready) == 1


def test_invalid_resets_readiness():
    ctx = _context()
    world = World(ctx).run(0.8)
    assert world.state.ready
    world.inp.invalid_count += 1
    step(world.state, world.inp, ctx)
    assert world.state.ready == []


def test_wrong_start_not_ready():
    ctx = _context()
    world = World(ctx, pose=(0.3, -1.0, math.pi / 2.0)).run(3.0)
    assert world.state.phase == 'WAITING' and 'not at the start' in world.state.reason


def test_other_publisher_blocks_start():
    ctx = _context()
    world = World(ctx)
    world.inp.other_cmd_publishers = 1
    world.run(3.0)
    assert world.state.phase == 'WAITING' and '/cmd_vel' in world.state.reason


# A start heading needing a turn at the wall is refused, not attempted
def test_start_heading_too_far_off():
    ctx = _context()
    start = ctx.route[0]
    world = World(ctx, pose=(start.x, start.y + 0.002, start.yaw + math.radians(4.0)))
    world.run(20.0, until=lambda w: w.state.index > 1)
    assert world.state.results[0]['outcome'] == 'settled'
    assert all(c[2] == 0.0 for c in world.commands)

    world = World(ctx, pose=(start.x, start.y + 0.002, start.yaw + math.radians(8.0))).run(5.0)
    assert world.state.phase == 'WAITING' and 'start heading' in world.state.reason

    ctx = _context(start_yaw_deg=30.0)
    world = World(ctx, pose=(start.x, start.y + 0.002, start.yaw + math.radians(20.0))).run(5.0)
    assert world.state.phase == 'ABORTED' and 'turn' in world.state.reason
    assert all(c[2] == 0.0 for c in world.commands)


# ----------------------------------------------------------------- dry run

def test_dry_run_never_commands_but_tracks_pushes():
    ctx = _context(motion=False, stop_after='corner1')
    world = World(ctx)
    world.push = True
    world.run(80.0, until=lambda w: w.state.phase == 'COMPLETE')

    assert world.state.phase == 'COMPLETE'
    assert all(c == ZERO for c in world.commands)


def test_dry_run_reports_faults_without_latching():
    ctx = _context(motion=False)
    world = World(ctx).run(2.0)
    world.inp.invalid_count += 1
    world.run(0.2)

    assert world.state.phase != 'ABORTED'
    assert ('would_abort', 'localisation reported invalid') in world.events


# ----------------------------------------------------------- latched faults

def _moving(**params):
    ctx = _context(**params)
    world = World(ctx).run(30.0, until=lambda w: w.state.phase == 'MOVING'
                           and w.state.index >= 2 and w.state.pause_until < w.now)
    assert world.state.phase == 'MOVING'
    return world


def test_invalid_event_latches():
    world = _moving()
    world.inp.invalid_count += 1        # a False arrived, then a True overwrote it
    world.run(0.1)
    assert world.state.phase == 'ABORTED'
    assert world.state.reason == 'localisation reported invalid'
    _assert_latched(world)


def test_stale_pose_latches():
    world = _moving()
    world.run(0.5, sensors=False)
    assert world.state.phase == 'ABORTED' and 'stale' in world.state.reason
    _assert_latched(world)


def test_stale_scan_latches():
    world = _moving()
    world.inp.scan_rx = world.now - 1.0
    original = world.publish

    def publish_without_scan():
        rx = world.inp.scan_rx
        original()
        world.inp.scan_rx = rx
    world.publish = publish_without_scan
    world.run(0.2)
    assert world.state.reason == 'lidar scan stale'
    _assert_latched(world)


def test_pose_jump_latches():
    world = _moving()
    world.pose = (world.pose[0] + 0.3, world.pose[1], world.pose[2])
    world.run(0.2)
    assert world.state.phase == 'ABORTED' and 'jumped' in world.state.reason
    _assert_latched(world)


def test_other_publisher_latches():
    world = _moving()
    world.inp.other_cmd_publishers = 1
    world.run(0.1)
    assert world.state.reason == 'another node is publishing /cmd_vel'
    _assert_latched(world)


def test_obstacle_latches():
    world = _moving()
    x, y, yaw = world.pose
    world.obstacles = _box(x + 0.22 * math.cos(yaw), y + 0.22 * math.sin(yaw))
    world.run(0.3)
    assert world.state.reason == 'obstacle in the path'
    _assert_latched(world)


def test_no_progress_latches():
    world = _moving()
    world.obey = False                  # a stalled robot: commands have no effect
    world.run(8.0)
    assert world.state.reason == 'no progress driving'
    # The stall never pushed the command past the speed limit
    assert max(math.hypot(c[0], c[1]) for c in world.commands) <= Params().max_speed + 1e-9
    _assert_latched(world)


def test_total_timeout_latches():
    world = _moving()
    world.ctx.params.total_timeout_s = world.now - world.state.started + 1.0
    world.run(2.0)
    assert world.state.reason == 'total time limit reached'
    _assert_latched(world)


def test_waypoint_timeout_latches():
    world = _moving(waypoint_slack_s=0.0, progress_window_s=1000.0, max_speed=0.10)
    world.obey = False
    world.run(60.0, until=lambda w: w.state.phase == 'ABORTED')
    assert world.state.reason == 'waypoint time limit reached'


def test_settling_drift_latches():
    ctx = _context(stop_after='staging')
    world = World(ctx).run(30.0, until=lambda w: w.state.phase == 'SETTLING'
                           and w.state.pause_until < w.now)
    world.pose = (world.pose[0] + 0.04, world.pose[1] + 0.04, world.pose[2])
    world.run(0.5)
    assert world.state.reason in ('moved off the waypoint while settling', 'pose jumped 0.057 m')
    _assert_latched(world)


@pytest.mark.parametrize('kwargs', [
    {'max_speed': 0.0},
    {'min_speed': 0.2},
    {'realign_deg': 2.0},
    {'settle_slack': 0.5},
    {'max_unknown_fraction': 1.5},
    {'protect_sector_deg': (100.0, -100.0)},
    {'ready_poses': 1},
])
def test_invalid_params(kwargs):
    with pytest.raises(ValueError):
        Params(**kwargs)
