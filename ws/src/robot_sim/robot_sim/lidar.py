# ws/src/robot_sim/robot_sim/lidar.py

import math
from dataclasses import dataclass

from robot_sim.world import raycast


# Transform the LiDAR mounting offset and yaw into the world frame
def lidar_world_pose(robot_pose, translation_m, yaw_rad):
    x, y, theta = robot_pose
    dx, dy = translation_m[0], translation_m[1]
    c, s = math.cos(theta), math.sin(theta)
    return x + c * dx - s * dy, y + s * dx + c * dy, theta + yaw_rad


# Return evenly spaced beam angles over a full turn, in the LiDAR frame
def beam_angles(beams):
    increment = 2.0 * math.pi / beams
    return [-math.pi + i * increment for i in range(beams)]


# Raycast every beam from the LiDAR's world pose
def simulate_ranges(lidar_pose, beams, segments, range_max):
    lx, ly, lyaw = lidar_pose
    return [
        float(raycast((lx, ly), lyaw + a, segments, range_max))
        for a in beam_angles(beams)
    ]


MISSING_RETURNS = ('range_max', 'zero')


# A simulated scan's format and error model; defaults reproduce the ideal scan
@dataclass(frozen=True)
class ScanModel:
    beams: int = 180
    rate_hz: float = 20.0
    range_min: float = 0.05
    range_max: float = 12.0
    missing_return: str = 'range_max'
    noise_std_m: float = 0.0
    dropout_prob: float = 0.0
    blind_sectors_deg: tuple[tuple[float, float], ...] = ()
    range_quantum_m: float = 0.0

    def __post_init__(self):
        if isinstance(self.beams, bool) or not isinstance(self.beams, int) or self.beams < 1:
            raise ValueError(f'beams must be a positive integer, got {self.beams!r}')
        for name in ('rate_hz', 'range_min', 'range_max', 'noise_std_m',
                     'dropout_prob', 'range_quantum_m'):
            if not math.isfinite(getattr(self, name)):
                raise ValueError(f'{name} must be finite')
        if self.rate_hz <= 0:
            raise ValueError('rate_hz must be positive')
        if not 0 <= self.range_min < self.range_max:
            raise ValueError('range limits must satisfy 0 <= range_min < range_max')
        if self.missing_return not in MISSING_RETURNS:
            raise ValueError(f'missing_return must be one of {MISSING_RETURNS}')
        if self.noise_std_m < 0:
            raise ValueError('noise_std_m must be non-negative')
        if not 0 <= self.dropout_prob <= 1:
            raise ValueError('dropout_prob must be within [0, 1]')
        if self.range_quantum_m < 0:
            raise ValueError('range_quantum_m must be non-negative')
        for sector in self.blind_sectors_deg:
            if len(sector) != 2 or not -180 <= sector[0] < sector[1] <= 180:
                raise ValueError(f'blind sector {sector!r} must be [start, end] within [-180, 180]')

    @property
    def missing_value(self):
        return self.range_max if self.missing_return == 'range_max' else 0.0

    @property
    def is_random(self):
        return self.noise_std_m > 0 or self.dropout_prob > 0


# Pair a flat [start, end, start, end, ...] list into blind sectors
def blind_sectors(flat_deg):
    values = [float(v) for v in flat_deg]
    if len(values) % 2:
        raise ValueError('blind sectors need an even number of angles')
    return tuple(zip(values[0::2], values[1::2]))


# Turn ideal raycast ranges into what the sensor would report
def apply_sensor_errors(ranges, angles, model, rng=None):
    if len(ranges) != len(angles):
        raise ValueError('ranges and angles must have the same length')
    if model.is_random and rng is None:
        raise ValueError('a random number generator is needed for noise or dropout')

    sectors = [
        (math.radians(start), math.radians(end))
        for start, end in model.blind_sectors_deg
    ]
    missing = model.missing_value
    quantum = model.range_quantum_m
    reported = []

    for true_range, angle in zip(ranges, angles):
        # Draw both values for every beam so each error keeps its own sequence
        if model.is_random:
            dropped = rng.random() < model.dropout_prob
            error = rng.gauss(0.0, model.noise_std_m)
        else:
            dropped, error = False, 0.0

        angle = math.atan2(math.sin(angle), math.cos(angle))
        blind = any(start <= angle <= end for start, end in sectors)

        if blind or dropped or not true_range < model.range_max:
            reported.append(missing)
            continue

        distance = true_range + error
        if quantum > 0:
            distance = round(distance / quantum) * quantum

        # Beyond range_max there is no return; below range_min is reported as measured
        if not distance < model.range_max:
            reported.append(missing)
        else:
            reported.append(max(0.0, distance))

    return reported
