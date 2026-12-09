"""Waypoint routes for the localisation acceptance test, and their clearance.

Pure geometry, no ROS. Every position comes from the arena and match
configuration (localisation/config), so nothing here knows the arena's size or
where home is.

The robot drives turn-then-drive (Strategy B): it turns on the spot, then
translates at a fixed heading. Each piece is checked separately:

    translation  the footprint's corners move in straight lines inside a convex
                 arena, so each corner's distance to each wall changes linearly
                 and its smallest value along the move is at one end
    turn         the corners sweep a circle of the footprint's half-diagonal

Closer to a wall than the general clearance is allowed only while moving away
from that wall: that is the departure from a start touching the home wall.
Every planned waypoint still needs the full clearance.
"""
import math
from dataclasses import dataclass

from localisation.frames import match_pose, wrap_angle


ROUTES = ('circuit', 'turn_test')


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    # Required heading on arrival, map frame; None accepts any heading.
    yaw: float | None = None


@dataclass(frozen=True)
class Leg:
    kind: str                  # 'turn' or 'drive'
    waypoint: str              # the waypoint this leg leads to
    start: tuple               # (x, y, yaw) at the start of the leg
    end: tuple                 # (x, y, yaw) at its end


# The route as waypoints; the first is the configured start, already occupied
def build_route(arena, footprint, match, route='circuit', inset_m=0.30,
                home_stop_inset_m=0.10, home_approach_m=0.30, stop_after=''):
    if route not in ROUTES:
        raise ValueError(f"route must be one of {', '.join(ROUTES)}, got {route!r}")
    half = arena.side_length_m / 2.0
    if not 0.0 < inset_m < half:
        raise ValueError('inset_m must be positive and inside the arena')
    if home_stop_inset_m < 0.0 or home_approach_m <= 0.0:
        raise ValueError('home_stop_inset_m must not be negative, home_approach_m must be positive')

    length = footprint[0]
    start = match_pose(arena, length, match, 'start')
    start_f, start_l, start_h = arena.pose_to_arena(*start)
    end_f, end_l, _ = arena.pose_to_arena(*home_pose(arena, footprint, match))
    c = half - inset_m

    def at(name, forward, left, heading=None):
        x, y, yaw = arena.pose_to_map(forward, left, 0.0 if heading is None else heading)
        return Waypoint(name, x, y, None if heading is None else yaw)

    waypoints = [at('start', start_f, start_l, start_h), at('staging', -c, start_l)]
    if route == 'circuit':
        waypoints += [
            at('corner1', -c, c),
            at('corner2', c, c),
            at('corner3', c, -c),
            at('corner4', -c, -c),
            # A long straight approach keeps the final heading square to the home wall
            at('return_staging', end_f + home_stop_inset_m + home_approach_m, end_l),
            at('home_stop', end_f + home_stop_inset_m, end_l),
        ]
    else:
        waypoints += [
            at('staging_left', -c, start_l, start_h + math.pi / 2.0),
            at('staging_back', -c, start_l, start_h),
        ]

    if stop_after:
        names = [w.name for w in waypoints]
        if stop_after not in names:
            raise ValueError(f"stop_after must be one of {', '.join(names)}, got {stop_after!r}")
        waypoints = waypoints[:names.index(stop_after) + 1]
    return waypoints


# The configured end pose (match.yaml end), which the safe home stop sits inward of
def home_pose(arena, footprint, match):
    return match_pose(arena, footprint[0], match, 'end')


# The footprint's corners in map coordinates
def footprint_corners(pose, footprint):
    x, y, yaw = pose
    hx, hy = footprint[0] / 2.0, footprint[1] / 2.0
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


# Each wall's nearest corner distance: home, opposite, right, left (negative = through it)
def wall_distances(pose, arena, footprint):
    half = arena.side_length_m / 2.0
    distances = [math.inf] * 4
    for x, y in footprint_corners(pose, footprint):
        forward, left = arena.map_to_arena(x, y)
        for i, d in enumerate((half + forward, half - forward, half + left, half - left)):
            distances[i] = min(distances[i], d)
    return distances


def pose_clearance(pose, arena, footprint):
    return min(wall_distances(pose, arena, footprint))


# Clearance left while turning on the spot at (x, y), through any angle
def turn_clearance(xy, arena, footprint):
    half = arena.side_length_m / 2.0
    forward, left = arena.map_to_arena(*xy)
    radius = math.hypot(footprint[0], footprint[1]) / 2.0
    return half - max(abs(forward), abs(left)) - radius


# Check a translation at fixed heading; returns (ok, smallest clearance, reason)
def translation_ok(start_pose, end_xy, arena, footprint, min_clearance_m, tolerance_m=1e-6):
    end_pose = (end_xy[0], end_xy[1], start_pose[2])
    before = wall_distances(start_pose, arena, footprint)
    after = wall_distances(end_pose, arena, footprint)
    closest = min(before + after)
    for d0, d1 in zip(before, after):
        if min(d0, d1) < -tolerance_m:
            return False, closest, 'footprint through a wall'
        # Closer than the clearance is allowed only while moving away from that wall
        if d1 < min_clearance_m and d1 <= d0 + 1e-9:
            reason = 'ends too close to a wall' if d0 >= min_clearance_m else \
                'moves closer to a wall it is already near'
            return False, closest, reason
    return True, closest, ''


# Strategy B: turn on the spot only when the bearing is more than realign_rad off
def plan_legs(route, realign_rad):
    legs = []
    x, y, yaw = route[0].x, route[0].y, route[0].yaw
    for w in route[1:]:
        if math.hypot(w.x - x, w.y - y) > 1e-9:
            bearing = math.atan2(w.y - y, w.x - x)
            if abs(wrap_angle(bearing - yaw)) > realign_rad:
                legs.append(Leg('turn', w.name, (x, y, yaw), (x, y, bearing)))
                yaw = bearing
            legs.append(Leg('drive', w.name, (x, y, yaw), (w.x, w.y, yaw)))
            x, y = w.x, w.y
        if w.yaw is not None and abs(wrap_angle(w.yaw - yaw)) > 1e-9:
            legs.append(Leg('turn', w.name, (x, y, yaw), (x, y, w.yaw)))
            yaw = w.yaw
    return legs


# Clearance of every leg: a list of (leg, clearance, ok, reason)
def check_route(route, arena, footprint, min_clearance_m, realign_rad):
    if route[0].yaw is None:
        raise ValueError('the first waypoint must have a heading')
    report = []
    for leg in plan_legs(route, realign_rad):
        if leg.kind == 'turn':
            clearance = turn_clearance(leg.start[:2], arena, footprint)
            ok = clearance >= min_clearance_m
            report.append((leg, clearance, ok, '' if ok else 'too close to a wall to turn'))
        else:
            ok, clearance, reason = translation_ok(
                leg.start, leg.end[:2], arena, footprint, min_clearance_m)
            # Every waypoint itself must have the full clearance
            if ok and pose_clearance(leg.end, arena, footprint) < min_clearance_m:
                ok, reason = False, 'ends too close to a wall'
            report.append((leg, clearance, ok, reason))
    return report
