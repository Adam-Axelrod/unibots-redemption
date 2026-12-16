# ws/src/robot_sim/robot_sim/dynamics.py

"""Body motion for the simulator: our robot's integration and the opponents.

Opponents are square bodies that start against the other three walls and drive
random, bounded, piecewise-constant body velocities. Bodies move one at a time
within a step, each checked against the walls and every other body at its
current pose, with swept substeps so no corner moves more than 1 cm between
checks. A blocked opponent stays where it is and picks a new movement on its
next step. Touching is allowed; overlapping is not.
"""

import math
import random
from dataclasses import dataclass

from robot_sim.collision import (
    collides_with_segments, footprint_segments, footprint_within_bounds,
    motion_collides, rectangles_overlap)


# Quarter turns anticlockwise from our home wall: opposite, right, left
OPPONENT_WALL_TURNS = (2, 1, 3)
MAX_OPPONENTS = len(OPPONENT_WALL_TURNS)


# Integrate body-frame velocities (mecanum: vy is real) over one step
def integrate_pose(pose, vx, vy, wz, dt):
    x, y, theta = pose
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    nx = x + (vx * cos_t - vy * sin_t) * dt
    ny = y + (vx * sin_t + vy * cos_t) * dt
    nt = math.atan2(math.sin(theta + wz * dt), math.cos(theta + wz * dt))
    return nx, ny, nt


@dataclass(frozen=True)
class OpponentConfig:
    count: int = 0
    seed: int = 0
    max_speed_m_s: float = 0.5
    max_turn_rad_s: float = math.pi
    hold_s: tuple[float, float] = (0.5, 2.0)
    footprint_m: tuple[float, float] = (0.2, 0.2)
    spawn_attempts: int = 100

    def __post_init__(self):
        if isinstance(self.count, bool) or not isinstance(self.count, int) \
                or not 0 <= self.count <= MAX_OPPONENTS:
            raise ValueError(f'opponent count must be 0 to {MAX_OPPONENTS}, got {self.count!r}')
        for name in ('max_speed_m_s', 'max_turn_rad_s'):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0):
                raise ValueError(f'{name} must be finite and non-negative')
        if len(self.hold_s) != 2 or not 0 < self.hold_s[0] <= self.hold_s[1]:
            raise ValueError('hold_s must be [min, max] with 0 < min <= max')
        if len(self.footprint_m) != 2 or min(self.footprint_m) <= 0:
            raise ValueError('footprint_m must be two positive lengths')
        if self.spawn_attempts < 1:
            raise ValueError('spawn_attempts must be positive')


# One opponent: its true pose, its own random stream and its current command
@dataclass
class Opponent:
    pose: tuple[float, float, float]
    rng: random.Random
    command: tuple[float, float, float] = (0.0, 0.0, 0.0)
    hold_left_s: float = 0.0
    blocked: bool = False


# Independent, reproducible streams per seed, opponent and purpose
def _stream(purpose, seed, index):
    return random.Random(f'opponent-{purpose}-{seed}-{index}')


# The arena's inner bounds (x_min, y_min, x_max, y_max), centred on the map origin
def arena_bounds(arena):
    h = arena.side_length_m / 2.0
    return -h, -h, h, h


# A pose touching a wall, facing inwards, like our own start rotated by quarter turns
def wall_pose(arena, quarter_turns, lateral_m, robot_length_m, inward_m=0.0):
    forward = -arena.side_length_m / 2.0 + robot_length_m / 2.0 + inward_m
    turn = quarter_turns * math.pi / 2.0
    c, s = math.cos(turn), math.sin(turn)
    return arena.pose_to_map(c * forward - s * lateral_m, s * forward + c * lateral_m, turn)


# Whether a footprint is inside the bounds, clear of the walls and of every body
def pose_is_clear(pose, footprint_m, walls, bounds, bodies):
    return (footprint_within_bounds(pose, footprint_m, bounds)
            and not collides_with_segments(pose, footprint_m, walls)
            and not any(rectangles_overlap(pose, footprint_m, p, f) for p, f in bodies))


# Place config.count opponents at the other walls, clear of each other and of `occupied`
def spawn_opponents(config, arena, walls, occupied=()):
    footprint = config.footprint_m
    _, lateral_limit = arena.start_lateral_bounds(footprint[1])
    bounds = arena_bounds(arena)
    bodies = list(occupied)
    opponents = []

    for index in range(config.count):
        rng = _stream('spawn', config.seed, index)
        for _ in range(config.spawn_attempts):
            lateral = rng.uniform(-lateral_limit, lateral_limit)
            pose = wall_pose(arena, OPPONENT_WALL_TURNS[index], lateral, footprint[0])
            if pose_is_clear(pose, footprint, walls, bounds, bodies):
                break
        else:
            raise ValueError(f'no clear spawn pose for opponent {index}')
        opponents.append(Opponent(pose, _stream('motion', config.seed, index)))
        bodies.append((pose, footprint))

    return opponents


# Draw a new body-frame command and how long to hold it; always four draws
def _new_command(opponent, config):
    rng = opponent.rng
    speed = rng.uniform(0.0, config.max_speed_m_s)
    direction = rng.uniform(-math.pi, math.pi)
    turn = rng.uniform(-config.max_turn_rad_s, config.max_turn_rad_s)
    opponent.hold_left_s = rng.uniform(*config.hold_s)
    opponent.command = (speed * math.cos(direction), speed * math.sin(direction), turn)


# Move each opponent in turn against the walls, the fixed bodies and the other opponents
def step_opponents(opponents, dt, config, walls, bounds, fixed_bodies=()):
    footprint = config.footprint_m

    for index, opponent in enumerate(opponents):
        if opponent.hold_left_s <= 0.0:
            _new_command(opponent, config)
        opponent.hold_left_s -= dt

        if opponent.command == (0.0, 0.0, 0.0):
            opponent.blocked = False
            continue
        target = integrate_pose(opponent.pose, *opponent.command, dt)

        others = list(fixed_bodies) + [
            (other.pose, footprint) for j, other in enumerate(opponents) if j != index]
        if (motion_collides(opponent.pose, target, footprint, walls, bodies=others)
                or not footprint_within_bounds(target, footprint, bounds)):
            opponent.blocked = True
            opponent.hold_left_s = 0.0
        else:
            opponent.pose = target
            opponent.blocked = False


# Outline segments of every opponent, for raycasting
def opponent_segments(opponents, footprint_m):
    return [segment for opponent in opponents
            for segment in footprint_segments(opponent.pose, footprint_m)]
