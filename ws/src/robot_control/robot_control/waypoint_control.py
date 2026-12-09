"""Turn-drive-stop waypoint control and its safety checks. Pure Python, no ROS.

The localisation_test node feeds `step()` the latest estimate, validity, scan and
clock 20 times a second and publishes what it returns. Rotation and translation
are never commanded together: ALIGNING turns only, MOVING drives straight
forward only, and a short pause of zero commands separates them.

Every fault in an active state latches ABORTED with a zero command. Nothing
clears it: the node has to be restarted. In a dry run (no motion) the same
checks run but only report, so the robot can be pushed round by hand.

All the numbers in Params are provisional until measured on the robot.
"""
import math
from dataclasses import dataclass, field

from robot_control.util import angle_diff
from robot_control.waypoints import translation_ok, turn_clearance


ZERO = (0.0, 0.0, 0.0)
ACTIVE = ('ALIGNING', 'MOVING', 'SETTLING')
DONE = ('COMPLETE', 'ABORTED')


@dataclass
class Params:
    # Translation
    max_speed: float = 0.10
    max_accel: float = 0.25
    kp: float = 0.8
    min_speed: float = 0.0
    # Rotation
    max_turn: float = 0.30
    max_turn_accel: float = 0.6
    k_theta: float = 1.0
    min_turn: float = 0.0
    # Arrival and settling
    pos_tolerance: float = 0.04
    yaw_tolerance_deg: float = 4.0
    realign_deg: float = 10.0
    near_realign_deg: float = 45.0
    near_distance_m: float = 0.15
    dwell_s: float = 2.0
    min_dwell_poses: int = 10
    settle_slack: float = 1.5
    pause_s: float = 0.5
    # Readiness
    ready_poses: int = 15
    ready_spread_m: float = 0.01
    ready_spread_deg: float = 1.0
    start_distance_m: float = 0.10
    start_yaw_deg: float = 5.0
    # Freshness, jumps, progress and time limits
    pose_timeout_s: float = 0.3
    valid_timeout_s: float = 0.3
    scan_timeout_s: float = 0.3
    jump_m: float = 0.05
    jump_deg: float = 5.0
    progress_window_s: float = 5.0
    progress_m: float = 0.02
    progress_deg: float = 3.0
    waypoint_slack_s: float = 10.0
    total_timeout_s: float = 300.0
    # Clearance and obstacle protection
    min_clearance_m: float = 0.08
    wall_tolerance_m: float = 0.02
    reaction_s: float = 0.25
    brake_decel: float = 0.25
    brake_margin_m: float = 0.03
    side_margin_m: float = 0.02
    turn_margin_m: float = 0.03
    speed_memory_s: float = 1.0
    max_gap_deg: float = 4.0
    max_unknown_fraction: float = 0.10
    protect_sector_deg: tuple = (-100.0, 100.0)

    def __post_init__(self):
        for name in ('max_speed', 'max_accel', 'kp', 'max_turn', 'max_turn_accel', 'k_theta',
                     'pos_tolerance', 'yaw_tolerance_deg', 'realign_deg', 'dwell_s',
                     'pose_timeout_s', 'valid_timeout_s', 'scan_timeout_s', 'progress_window_s',
                     'total_timeout_s', 'brake_decel', 'speed_memory_s', 'max_gap_deg'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value > 0):
                raise ValueError(f'{name} must be positive, got {value}')
        for name in ('min_speed', 'min_turn', 'pause_s', 'reaction_s', 'brake_margin_m',
                     'side_margin_m', 'turn_margin_m', 'jump_m', 'jump_deg', 'progress_m',
                     'progress_deg', 'waypoint_slack_s', 'min_clearance_m', 'start_distance_m',
                     'wall_tolerance_m', 'near_distance_m',
                     'start_yaw_deg', 'ready_spread_m', 'ready_spread_deg'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0):
                raise ValueError(f'{name} must not be negative, got {value}')
        if self.min_speed > self.max_speed or self.min_turn > self.max_turn:
            raise ValueError('minimum speeds must not exceed the maxima')
        if not self.yaw_tolerance_deg <= self.realign_deg <= self.near_realign_deg < 90.0:
            raise ValueError('need yaw_tolerance_deg <= realign_deg <= near_realign_deg < 90')
        if self.settle_slack < 1.0:
            raise ValueError('settle_slack must be at least 1')
        if self.min_dwell_poses < 1 or self.ready_poses < 2:
            raise ValueError('min_dwell_poses must be >= 1 and ready_poses >= 2')
        if not 0 <= self.max_unknown_fraction <= 1:
            raise ValueError('max_unknown_fraction must be within [0, 1]')
        sector = tuple(float(v) for v in self.protect_sector_deg)
        if len(sector) != 2 or not -180.0 <= sector[0] < sector[1] <= 180.0:
            raise ValueError('protect_sector_deg must be [start, end] within [-180, 180]')
        self.protect_sector_deg = sector


# ------------------------------------------------------------------ the scan

@dataclass(frozen=True)
class ScanView:
    """One scan in the robot's frame. status: 'hit', 'near' (closer than
    range_min, but a return) or 'none' (no usable return)."""
    origin: tuple
    angles: list               # beam directions, robot frame, radians
    ranges: list
    status: list
    range_min: float
    increment: float

    def points(self):
        ox, oy = self.origin
        return [(ox + r * math.cos(a), oy + r * math.sin(a))
                for a, r, s in zip(self.angles, self.ranges, self.status) if s == 'hit']


# Turn a LaserScan's numbers into a ScanView, with the lidar's mounting applied
def scan_view(ranges, angle_min, increment, range_min, range_max, mount_xy, mount_yaw):
    angles, values, status = [], [], []
    for i, r in enumerate(ranges):
        angles.append(angle_diff(mount_yaw + angle_min + i * increment, 0.0))
        values.append(float(r))
        if not math.isfinite(r) or r <= 0.0 or r >= range_max:
            status.append('none')
        elif r <= range_min:
            status.append('near')
        else:
            status.append('hit')
    return ScanView(tuple(mount_xy[:2]), angles, values, status, float(range_min),
                    abs(float(increment)))


def _in_box(px, py, hx, hy):
    return abs(px) <= hx and abs(py) <= hy


# Distance needed to stop from the fastest of the recent and proposed speeds
def stopping_distance(speed, scan_age_s, p):
    return speed * (p.reaction_s + max(0.0, scan_age_s)) + speed * speed / (2.0 * p.brake_decel) \
        + p.brake_margin_m


def _in_sector(angle, sector_deg):
    return math.radians(sector_deg[0]) <= angle <= math.radians(sector_deg[1])


# Check the beams through a region: obstacles, unknown gaps and blind directions
def _check_beams(view, beams, sector_deg, p, blocked_at):
    if not beams:
        return False, 'no beams cover the path'
    unknown = run = longest = 0
    for i in beams:
        if not _in_sector(view.angles[i], sector_deg):
            return False, 'path outside the protected lidar sector'
        s = view.status[i]
        if s == 'near':
            return False, 'obstacle closer than the lidar minimum range'
        if s == 'hit' and blocked_at(i):
            return False, 'obstacle in the path'
        if s == 'none':
            unknown += 1
            run += 1
            longest = max(longest, run)
        else:
            run = 0
    if longest * math.degrees(view.increment) > p.max_gap_deg:
        return False, f'gap of {longest} beams without returns across the path'
    if unknown > p.max_unknown_fraction * len(beams):
        return False, f'{unknown} of {len(beams)} beams across the path have no return'
    return True, ''


# Beams whose direction from the lidar passes through any of the given points
def _beams_towards(view, points):
    ox, oy = view.origin
    reach = [math.atan2(py - oy, px - ox) for px, py in points
             if math.hypot(px - ox, py - oy) >= view.range_min]
    if not reach:
        return []
    # The points span less than half a turn as seen from inside the footprint
    centre = math.atan2(sum(math.sin(a) for a in reach), sum(math.cos(a) for a in reach))
    offsets = [angle_diff(a, centre) for a in reach]
    low, high = centre + min(offsets), centre + max(offsets)
    half = view.increment / 2.0
    return [i for i, a in enumerate(view.angles)
            if angle_diff(a, low) >= -half and angle_diff(high, a) >= -half]


# Is it safe to translate the footprint `distance` along unit direction (ux, uy)?
def translation_guard(view, direction, distance, footprint, p):
    ux, uy = direction
    hx = footprint[0] / 2.0
    hy = footprint[1] / 2.0 + p.side_margin_m
    # The region the footprint sweeps, sampled along its outline
    samples = []
    for k in range(9):
        s = distance * k / 8.0
        for cx, cy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy), (hx, 0.0), (0.0, hy), (0.0, -hy)):
            samples.append((cx + s * ux, cy + s * uy))
    swept = [q for q in samples if not _in_box(q[0], q[1], hx, hy)]
    beams = _beams_towards(view, swept)

    def blocked_at(i):
        ox, oy = view.origin
        px = ox + view.ranges[i] * math.cos(view.angles[i])
        py = oy + view.ranges[i] * math.sin(view.angles[i])
        steps = max(1, math.ceil(distance / 0.01))
        return any(_in_box(px - s * ux, py - s * uy, hx, hy)
                   for s in (distance * k / steps for k in range(steps + 1)))

    return _check_beams(view, beams, p.protect_sector_deg, p, blocked_at)


# Is it safe to turn on the spot? Anything within the swept circle blocks it.
# Behind the protected sector the lidar is blind: only known walls are checked there.
def rotation_guard(view, footprint, p):
    radius = math.hypot(footprint[0], footprint[1]) / 2.0 + p.turn_margin_m
    beams = [i for i, a in enumerate(view.angles) if _in_sector(a, p.protect_sector_deg)]

    def blocked_at(i):
        ox, oy = view.origin
        return math.hypot(ox + view.ranges[i] * math.cos(view.angles[i]),
                          oy + view.ranges[i] * math.sin(view.angles[i])) <= radius

    return _check_beams(view, beams, p.protect_sector_deg, p, blocked_at)


# ------------------------------------------------------------- the controller

# Proportional speed towards the target in the robot frame, limited and ramped
def body_velocity(target_xy, pose, last_speed, dt, p):
    x, y, yaw = pose
    ex, ey = target_xy[0] - x, target_xy[1] - y
    distance = math.hypot(ex, ey)
    if distance < 1e-9:
        return 0.0, 0.0
    speed = min(p.kp * distance, p.max_speed, last_speed + p.max_accel * dt)
    if p.min_speed > 0.0:
        speed = max(speed, min(p.min_speed, p.max_speed))
    c, s = math.cos(yaw), math.sin(yaw)
    return speed * (c * ex + s * ey) / distance, speed * (-s * ex + c * ey) / distance


def turn_rate(target_yaw, yaw, last_rate, dt, p):
    error = angle_diff(target_yaw, yaw)
    rate = max(-p.max_turn, min(p.max_turn, p.k_theta * error))
    limit = abs(last_rate) + p.max_turn_accel * dt
    rate = max(-limit, min(limit, rate))
    if p.min_turn > 0.0 and abs(rate) < p.min_turn:
        rate = math.copysign(p.min_turn, error)
    return rate


@dataclass
class Inputs:
    now: float
    pose: tuple | None = None          # latest estimate (x, y, yaw)
    pose_rx: float | None = None       # when it was received, monotonic seconds
    pose_seq: int = 0                  # counts distinct pose messages
    pose_stamp: float | None = None
    valid: bool | None = None          # latest /localisation/valid
    valid_rx: float | None = None
    invalid_count: int = 0             # every False ever received
    scan: ScanView | None = None
    scan_rx: float | None = None
    other_cmd_publishers: int = 0


@dataclass
class Context:
    route: list
    arena: object
    footprint: tuple
    params: Params
    motion: bool
    end_pose: tuple | None = None


@dataclass
class State:
    phase: str = 'WAITING'
    index: int = 1
    reason: str = ''
    warning: str = ''
    started: float | None = None
    phase_since: float = 0.0
    waypoint_since: float = 0.0
    waypoint_budget: float = math.inf
    pause_until: float = 0.0
    target_yaw: float | None = None
    last_tick: float | None = None
    last_seq: int = 0
    last_pose: tuple | None = None
    last_pose_rx: float | None = None
    invalid_seen: int = 0
    ready: list = field(default_factory=list)
    best: float = math.inf
    best_since: float = 0.0
    dwell: list = field(default_factory=list)
    dwell_stamp: float | None = None
    last_cmd: tuple = ZERO
    intended: tuple = ZERO
    speeds: list = field(default_factory=list)
    results: list = field(default_factory=list)


def _spread(poses):
    mx = sum(p[0] for p in poses) / len(poses)
    my = sum(p[1] for p in poses) / len(poses)
    position = max(math.hypot(p[0] - mx, p[1] - my) for p in poses)
    heading = max(abs(angle_diff(p[2], poses[0][2])) for p in poses)
    return position, heading


def _mean_pose(poses):
    yaw = math.atan2(sum(math.sin(p[2]) for p in poses), sum(math.cos(p[2]) for p in poses))
    return (sum(p[0] for p in poses) / len(poses), sum(p[1] for p in poses) / len(poses), yaw)


# Readiness: why the robot may not start yet, or '' when it may
def _not_ready(s, inp, ctx):
    p = ctx.params
    start = ctx.route[0]
    if len(s.ready) < p.ready_poses:
        return f'waiting for {p.ready_poses} consecutive valid poses ({len(s.ready)} so far)'
    position, heading = _spread(s.ready[-p.ready_poses:])
    if position > p.ready_spread_m or heading > math.radians(p.ready_spread_deg):
        return f'estimate not steady: {position * 1000:.0f} mm, {math.degrees(heading):.1f} deg'
    x, y, yaw = s.ready[-1]
    if math.hypot(x - start.x, y - start.y) > p.start_distance_m:
        return f'not at the start: {math.hypot(x - start.x, y - start.y):.2f} m away'
    if abs(angle_diff(start.yaw, yaw)) > math.radians(p.start_yaw_deg):
        return f'not facing the start heading: {math.degrees(angle_diff(start.yaw, yaw)):.0f} deg off'
    return ''


# Data and time faults that stop an active run; '' when there are none
def _fault(s, inp, ctx, new_invalid):
    p = ctx.params
    if new_invalid:
        return 'localisation reported invalid'
    if inp.valid is not True:
        return 'localisation not valid'
    if inp.pose_rx is None or inp.now - inp.pose_rx > p.pose_timeout_s:
        return 'localisation pose stale'
    if inp.valid_rx is None or inp.now - inp.valid_rx > p.valid_timeout_s:
        return 'localisation validity stale'
    if inp.scan_rx is None or inp.now - inp.scan_rx > p.scan_timeout_s:
        return 'lidar scan stale'
    if ctx.motion and inp.other_cmd_publishers > 0:
        return 'another node is publishing /cmd_vel'
    if ctx.motion and inp.now - s.started > p.total_timeout_s:
        return 'total time limit reached'
    if ctx.motion and inp.now - s.waypoint_since > s.waypoint_budget:
        return 'waypoint time limit reached'
    return ''


def _jump(s, inp, ctx):
    p = ctx.params
    if s.last_pose is None or s.last_pose_rx is None:
        return ''
    dt = max(0.0, inp.pose_rx - s.last_pose_rx)
    moved = math.hypot(inp.pose[0] - s.last_pose[0], inp.pose[1] - s.last_pose[1])
    turned = abs(angle_diff(inp.pose[2], s.last_pose[2]))
    if moved > p.max_speed * dt + p.jump_m:
        return f'pose jumped {moved:.3f} m'
    if turned > p.max_turn * dt + math.radians(p.jump_deg):
        return f'heading jumped {math.degrees(turned):.1f} deg'
    return ''


def _record(s, ctx, outcome, reason=''):
    w = ctx.route[s.index]
    row = {'index': s.index, 'name': w.name, 'target': (w.x, w.y, w.yaw),
           'outcome': outcome, 'reason': reason, 'time': None, 'estimate': None,
           'spread_m': None, 'pose_stamp': s.dwell_stamp}
    if s.dwell:
        row['estimate'] = _mean_pose(s.dwell)
        row['spread_m'] = _spread(s.dwell)[0]
    s.results.append(row)
    return row


def _abort(s, ctx, inp, reason, events):
    if s.phase in ACTIVE and s.index < len(ctx.route):
        _record(s, ctx, 'aborted', reason)
    s.phase, s.reason = 'ABORTED', reason
    s.last_cmd = ZERO
    events.append(('aborted', reason))
    return ZERO


def _enter(s, phase, now, events):
    if phase != s.phase:
        events.append(('phase', phase))
    s.phase, s.phase_since = phase, now
    s.best, s.best_since = math.inf, now


# Make s.index the active waypoint and give it a time budget
def _start_waypoint(s, ctx, inp, events):
    p = ctx.params
    if s.index >= len(ctx.route):
        _enter(s, 'COMPLETE', inp.now, events)
        events.append(('complete', ''))
        return
    w = ctx.route[s.index]
    x, y, yaw = inp.pose
    distance = math.hypot(w.x - x, w.y - y)
    turn = abs(angle_diff(math.atan2(w.y - y, w.x - x), yaw)) if distance > p.pos_tolerance else 0.0
    if w.yaw is not None:
        turn += math.pi
    s.waypoint_budget = (2.0 * distance / p.max_speed + 2.0 * turn / p.max_turn
                         + p.dwell_s + 6.0 * p.pause_s + p.waypoint_slack_s)
    s.waypoint_since = inp.now
    events.append(('waypoint', w.name))
    _begin(s, ctx, inp, events)


# Turn, drive or settle, whichever the active waypoint needs first
def _begin(s, ctx, inp, events):
    p = ctx.params
    w = ctx.route[s.index]
    x, y, yaw = inp.pose
    distance = math.hypot(w.x - x, w.y - y)
    s.dwell, s.dwell_stamp = [], None
    if distance > p.pos_tolerance:
        bearing = math.atan2(w.y - y, w.x - x)
        cone = p.near_realign_deg if distance < p.near_distance_m else p.realign_deg
        if abs(angle_diff(bearing, yaw)) > math.radians(cone):
            s.target_yaw = bearing
            _enter(s, 'ALIGNING', inp.now, events)
        else:
            _enter(s, 'MOVING', inp.now, events)
    elif w.yaw is not None and abs(angle_diff(w.yaw, yaw)) > math.radians(p.yaw_tolerance_deg):
        s.target_yaw = w.yaw
        _enter(s, 'ALIGNING', inp.now, events)
    else:
        _enter(s, 'SETTLING', inp.now, events)
    s.pause_until = inp.now + p.pause_s


def _progress(s, value, amount, inp, ctx):
    if value < s.best - amount:
        s.best, s.best_since = value, inp.now
    elif s.best == math.inf:
        s.best, s.best_since = value, inp.now
    return not ctx.motion or inp.now - s.best_since <= ctx.params.progress_window_s


def step(s, inp, ctx):
    """Advance the state machine one tick. Returns (command, events)."""
    p = ctx.params
    events = []
    dt = 0.0 if s.last_tick is None else max(0.0, inp.now - s.last_tick)
    s.last_tick = inp.now
    new_pose = inp.pose is not None and inp.pose_seq != s.last_seq
    new_invalid = inp.invalid_count > s.invalid_seen
    s.invalid_seen = inp.invalid_count

    if s.phase in DONE:
        s.last_cmd = ZERO
        return ZERO, events

    def fail(reason):
        # A real run stops for good; a dry run reports and carries on
        if ctx.motion:
            return _abort(s, ctx, inp, reason, events)
        if reason != s.warning:
            events.append(('would_abort', reason))
        s.warning = reason
        return None

    if new_pose and s.phase in ACTIVE:
        jump = _jump(s, inp, ctx)
        if jump and fail(jump) is not None:
            return ZERO, events
    if new_pose:
        s.last_seq, s.last_pose, s.last_pose_rx = inp.pose_seq, inp.pose, inp.pose_rx

    # -------------------------------------------------------------- waiting
    if s.phase in ('WAITING', 'READY'):
        if new_invalid or inp.valid is not True:
            s.ready = []
        elif new_pose:
            s.ready = (s.ready + [inp.pose])[-p.ready_poses:]
        if s.phase == 'READY':
            return ZERO, events
        stale = (inp.pose_rx is None or inp.now - inp.pose_rx > p.pose_timeout_s
                 or inp.valid_rx is None or inp.now - inp.valid_rx > p.valid_timeout_s
                 or inp.scan_rx is None or inp.now - inp.scan_rx > p.scan_timeout_s)
        reason = 'waiting for fresh pose, validity and scan' if stale else _not_ready(s, inp, ctx)
        if not reason and ctx.motion and inp.other_cmd_publishers > 0:
            reason = 'another node is publishing /cmd_vel'
        s.reason = reason
        if reason:
            return ZERO, events
        s.started = inp.now
        events.append(('ready', ''))
        if len(ctx.route) < 2:
            _enter(s, 'READY', inp.now, events)        # stationary observation
            return ZERO, events
        s.index = 1
        _start_waypoint(s, ctx, inp, events)
        return ZERO, events

    # ------------------------------------------------------------- active
    fault = _fault(s, inp, ctx, new_invalid)
    if fault:
        if fail(fault) is not None:
            return ZERO, events
    elif not ctx.motion:
        s.warning = ''

    pose = inp.pose
    if pose is None:
        return ZERO, events
    w = ctx.route[s.index]
    cmd = ZERO
    if inp.now < s.pause_until:
        s.last_cmd = ZERO
        return ZERO, events

    if s.phase == 'ALIGNING':
        error = abs(angle_diff(s.target_yaw, pose[2]))
        if error <= math.radians(p.yaw_tolerance_deg):
            _begin(s, ctx, inp, events)
            s.last_cmd = ZERO
            return ZERO, events
        reason = ''
        if turn_clearance(pose[:2], ctx.arena, ctx.footprint) < p.min_clearance_m:
            reason = 'too close to a wall to turn'
        elif inp.scan is not None:
            ok, why = rotation_guard(inp.scan, ctx.footprint, p)
            reason = '' if ok else why
        if reason and fail(reason) is not None:
            return ZERO, events
        if not _progress(s, error, math.radians(p.progress_deg), inp, ctx):
            return _abort(s, ctx, inp, 'no progress turning', events), events
        cmd = (0.0, 0.0, turn_rate(s.target_yaw, pose[2], s.last_cmd[2], dt, p))

    elif s.phase == 'MOVING':
        distance = math.hypot(w.x - pose[0], w.y - pose[1])
        if distance <= p.pos_tolerance:
            _begin(s, ctx, inp, events)
            s.last_cmd = ZERO
            return ZERO, events
        bearing = math.atan2(w.y - pose[1], w.x - pose[0])
        cone = p.near_realign_deg if distance < p.near_distance_m else p.realign_deg
        if abs(angle_diff(bearing, pose[2])) > math.radians(cone):
            # Stop translating first; the pause lets the robot come to rest
            _begin(s, ctx, inp, events)
            s.last_cmd = ZERO
            return ZERO, events
        # Forward only: any sideways component sweeps the flanks beside the
        # rear corners, which the lidar cannot see. Heading is ALIGNING's job.
        last_speed = math.hypot(s.last_cmd[0], s.last_cmd[1])
        vx, _ = body_velocity((w.x, w.y), pose, last_speed, dt, p)
        vx, vy = max(0.0, vx), 0.0
        speed = vx
        s.speeds = [(t, v) for t, v in s.speeds if inp.now - t <= p.speed_memory_s]
        fastest = max([speed] + [v for _, v in s.speeds])
        scan_age = 0.0 if inp.scan_rx is None else inp.now - inp.scan_rx
        reach = stopping_distance(fastest, scan_age, p)
        # The map check covers what is commanded before the next tick looks again
        along = min(reach, distance * math.cos(angle_diff(bearing, pose[2])))
        path_end = (pose[0] + along * math.cos(pose[2]), pose[1] + along * math.sin(pose[2]))
        reason = ''
        ok, _, why = translation_ok(pose, path_end, ctx.arena, ctx.footprint,
                                    p.min_clearance_m, p.wall_tolerance_m)
        if not ok:
            reason = why
        elif inp.scan is None:
            reason = 'no lidar scan'
        elif speed > 0.0:
            ok, why = translation_guard(inp.scan, (1.0, 0.0), reach, ctx.footprint, p)
            reason = '' if ok else why
        if reason and fail(reason) is not None:
            return ZERO, events
        if not _progress(s, distance, p.progress_m, inp, ctx):
            return _abort(s, ctx, inp, 'no progress driving', events), events
        cmd = (vx, vy, 0.0)
        s.speeds.append((inp.now, speed))

    elif s.phase == 'SETTLING':
        tolerance = p.settle_slack * p.pos_tolerance
        if new_pose:
            s.dwell.append(pose)
            s.dwell_stamp = inp.pose_stamp
        outside = math.hypot(w.x - pose[0], w.y - pose[1]) > tolerance or (
            w.yaw is not None
            and abs(angle_diff(w.yaw, pose[2])) > p.settle_slack * math.radians(p.yaw_tolerance_deg))
        if outside:
            if ctx.motion:
                return _abort(s, ctx, inp, 'moved off the waypoint while settling', events), events
            _begin(s, ctx, inp, events)       # pushed off by hand: carry on
            return ZERO, events
        if inp.now - s.phase_since >= p.pause_s + p.dwell_s and len(s.dwell) >= p.min_dwell_poses:
            row = _record(s, ctx, 'settled')
            row['time'] = inp.now - s.started
            events.append(('settled', w.name))
            s.index += 1
            _start_waypoint(s, ctx, inp, events)

    # Ramps follow the intended command, so a dry run shows what would be sent
    s.last_cmd = s.intended = cmd
    return (cmd if ctx.motion else ZERO), events


# Outcome of a run, in the terms the report uses
def summary(s, ctx):
    route = ctx.route
    settled = [r for r in s.results if r['outcome'] == 'settled']
    out = {
        'phase': s.phase,
        'reason': s.reason,
        'waypoints_settled': len(settled),
        'waypoints_planned': len(route) - 1,
        'home_stop_reached': any(r['name'] == 'home_stop' for r in settled),
        'end_pose_reached': False,
    }
    home = [r for r in settled if r['name'] == 'home_stop']
    if home and ctx.end_pose is not None:
        x, y, yaw = home[0]['estimate']
        ex, ey, eyaw = ctx.end_pose
        out['end_pose_offset_m'] = math.hypot(ex - x, ey - y)
        out['end_pose_heading_offset_deg'] = math.degrees(abs(angle_diff(eyaw, yaw)))
        out['end_pose_reached'] = (out['end_pose_offset_m'] <= ctx.params.pos_tolerance
                                   and out['end_pose_heading_offset_deg']
                                   <= ctx.params.yaw_tolerance_deg)
    return out
