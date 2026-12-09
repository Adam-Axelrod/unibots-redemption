# ws/src/robot_sim/test/test_lidar.py

import math

import pytest

from localisation.sensors import lidar_mount, load_sensor_config
import random
import statistics
from pathlib import Path

import yaml

from localisation.scan_matcher import preprocess_scan
from robot_sim.lidar import (
    ScanModel,
    apply_sensor_errors,
    beam_angles,
    blind_sectors,
    lidar_world_pose,
    simulate_ranges,
)


HALF = 1.25
ARENA = [
    ((-HALF, -HALF), (HALF, -HALF)),
    ((HALF, -HALF), (HALF, HALF)),
    ((HALF, HALF), (-HALF, HALF)),
    ((-HALF, HALF), (-HALF, -HALF)),
]
OFFSET = (0.020, 0.0)
YAW = 0.0


# The configured mounting is 20 mm forward, 144 mm up and facing forward
def test_configured_mount():
    (x, y, z), (roll, pitch, yaw) = lidar_mount(load_sensor_config())

    assert (x, y, z) == pytest.approx((0.020, 0.0, 0.144))
    assert (roll, pitch, yaw) == pytest.approx((0.0, 0.0, YAW))


# The forward offset rotates with the robot
def test_offset_follows_heading():
    x, y, yaw = lidar_world_pose((1.0, 2.0, math.pi / 2.0), OFFSET, YAW)

    assert (x, y) == pytest.approx((1.0, 2.02))
    assert yaw == pytest.approx(math.pi / 2.0)


# The last beam stops one increment short of a full turn
def test_beam_angles():
    angles = beam_angles(360)

    assert angles[0] == pytest.approx(-math.pi)
    assert angles[-1] == pytest.approx(math.pi - math.radians(1.0))


# At yaw 0, LiDAR 0 degrees is robot forward and +90 degrees is robot left
def test_ranges_from_lidar_origin():
    beams = 360
    lidar = lidar_world_pose((0.0, 0.0, 0.0), OFFSET, YAW)
    ranges = simulate_ranges(lidar, beams, ARENA, 12.0)

    # Index of LiDAR angle a is (a + 180) degrees
    back, right, forward, left = ranges[0], ranges[90], ranges[180], ranges[270]

    assert forward == pytest.approx(HALF - 0.020)
    assert back == pytest.approx(HALF + 0.020)
    assert left == pytest.approx(HALF)
    assert right == pytest.approx(HALF)


# A wall just ahead of the robot must appear at LiDAR 0 degrees, whichever way the robot faces
@pytest.mark.parametrize('heading', [0.0, math.pi / 2.0, -2.0])
def test_forward_beam_follows_robot_heading(heading):
    c, s = math.cos(heading), math.sin(heading)
    # A short wall across the robot's forward axis, 0.5 m ahead of its centre
    centre = (0.5 * c, 0.5 * s)
    wall = [((centre[0] + 0.3 * s, centre[1] - 0.3 * c),
             (centre[0] - 0.3 * s, centre[1] + 0.3 * c))]

    (tx, ty, _), (_, _, yaw) = lidar_mount(load_sensor_config())
    lidar = lidar_world_pose((0.0, 0.0, heading), (tx, ty), yaw)
    ranges = simulate_ranges(lidar, 360, wall, 12.0)

    assert ranges[180] == pytest.approx(0.5 - tx)
    assert min(ranges) == pytest.approx(ranges[180])


# The launch-file TF publishes the same mounting the simulator and localisation read
def test_static_tf_matches_sensor_config():
    from robot_bringup.lidar_tf import lidar_transform

    config = load_sensor_config()
    (x, y, z), (roll, pitch, yaw) = lidar_mount(config)
    node = lidar_transform()
    # launch_ros keeps the raw arguments privately; they are plain strings here
    args = node._Node__arguments

    assert [float(a) for a in args[:6]] == pytest.approx([x, y, z, yaw, pitch, roll])
    assert args[6:] == [config['robot']['base_frame'], config['lidar']['frame_id']]
    assert yaw == pytest.approx(0.0)


MS200_PATH = Path(__file__).resolve().parent.parent / 'config' / 'ms200.yaml'
MS200_PARAMS = yaml.safe_load(MS200_PATH.read_text(encoding='utf-8'))['sim_node']['ros__parameters']


# Build the ScanModel that sim_node builds from the realistic profile
def _ms200(**overrides):
    p = MS200_PARAMS
    fields = dict(
        beams=p['scan_beams'],
        rate_hz=p['scan_rate'],
        range_min=p['scan_range_min'],
        range_max=p['scan_range_max'],
        missing_return=p['scan_missing_return'],
        noise_std_m=p['scan_noise_std_m'],
        dropout_prob=p['scan_dropout_prob'],
        range_quantum_m=p['scan_range_quantum_m'],
    )
    fields.update(overrides)
    return ScanModel(**fields)


def _arena_scan(beams, pose=(0.3, -0.4, 0.7)):
    lidar = lidar_world_pose(pose, OFFSET, YAW)
    return simulate_ranges(lidar, beams, ARENA, 12.0)


# The default model is the ideal sensor and leaves every range untouched
def test_ideal_scan_unchanged():
    model = ScanModel()
    ranges = _arena_scan(model.beams) + [12.0]
    angles = beam_angles(model.beams) + [0.0]

    assert not model.is_random
    assert model.missing_value == 12.0
    assert apply_sensor_errors(ranges, angles, model) == ranges


# The realistic profile matches the measured board scan format
def test_ms200_profile():
    model = _ms200()

    assert (model.beams, model.rate_hz) == (360, 12.5)
    assert (model.range_min, model.range_max) == (0.12, 8.0)
    assert model.missing_value == 0.0
    assert model.range_quantum_m == 0.001
    assert model.blind_sectors_deg == ()
    assert 'translation_m' not in str(MS200_PARAMS)


# The same seed gives the same errors; a different one does not
def test_errors_reproducible():
    model = _ms200()
    ranges = _arena_scan(model.beams)
    angles = beam_angles(model.beams)

    def two_scans(seed):
        rng = random.Random(seed)
        return [apply_sensor_errors(ranges, angles, model, rng) for _ in range(2)]

    first, second = two_scans(7)

    assert [first, second] == two_scans(7)
    assert first != second
    assert first != two_scans(8)[0]


# Dropout uses its own draws, so changing it leaves the noise on surviving beams alone
def test_dropout_keeps_noise_sequence():
    ranges = [1.0] * 2000
    angles = [0.0] * 2000
    noisy = apply_sensor_errors(ranges, angles, ScanModel(noise_std_m=0.01), random.Random(3))
    dropped = apply_sensor_errors(
        ranges, angles, ScanModel(noise_std_m=0.01, dropout_prob=0.3), random.Random(3))

    kept = [(a, b) for a, b in zip(noisy, dropped) if b != 12.0]

    assert 0 < len(kept) < len(ranges)
    assert all(a == b for a, b in kept)


# Noise is zero-mean with the configured standard deviation
def test_noise_statistics():
    n, sigma = 20000, 0.010
    errors = [
        r - 2.0
        for r in apply_sensor_errors(
            [2.0] * n, [0.0] * n, ScanModel(noise_std_m=sigma), random.Random(1))
    ]

    # Five standard errors of the mean and of the standard deviation
    assert abs(statistics.fmean(errors)) < 5 * sigma / math.sqrt(n)
    assert statistics.stdev(errors) == pytest.approx(sigma, abs=5 * sigma / math.sqrt(2 * n))


# Dropouts are Bernoulli with the configured probability, and read as missing
@pytest.mark.parametrize('prob', [0.02, 0.3])
def test_dropout_frequency(prob):
    n = 20000
    model = _ms200(noise_std_m=0.0, dropout_prob=prob)
    reported = apply_sensor_errors([2.0] * n, [0.0] * n, model, random.Random(2))

    fraction = reported.count(0.0) / n
    assert abs(fraction - prob) < 5 * math.sqrt(prob * (1 - prob) / n)
    assert set(reported) == {0.0, 2.0}


# Beams inside a blind sector are missing, including at its edges
def test_blind_sectors():
    model = ScanModel(beams=360, blind_sectors_deg=blind_sectors([169.5, 180, -180, -169.5, -10.5, 10.5]))
    angles = beam_angles(360)
    reported = apply_sensor_errors([1.0] * 360, angles, model)

    blind = {i for i, r in enumerate(reported) if r == model.missing_value}
    degrees = {round(math.degrees(angles[i])) for i in blind}

    assert degrees == set(range(-180, -169)) | set(range(-10, 11)) | set(range(170, 180))


# Ranges are rounded to the nearest quantum
def test_range_quantisation():
    model = ScanModel(range_quantum_m=0.001)
    reported = apply_sensor_errors([1.23449, 1.23451, 0.0004], [0.0] * 3, model)

    assert reported == pytest.approx([1.234, 1.235, 0.0])
    assert all(r == pytest.approx(round(r, 3), abs=1e-12) for r in reported)


# No return, or noise past range_max, is missing; short ranges are reported as measured
def test_missing_and_short_returns():
    model = _ms200(noise_std_m=0.0, dropout_prob=0.0)
    reported = apply_sensor_errors([8.0, 9.5, 7.9, 0.05, 0.12], [0.0] * 5, model)

    assert reported == pytest.approx([0.0, 0.0, 7.9, 0.05, 0.12])


# Noise never turns a missing return into a measurement or a range below zero
def test_noise_does_not_create_returns():
    n = 5000
    model = ScanModel(range_min=0.12, range_max=8.0, missing_return='zero',
                      noise_std_m=0.5, dropout_prob=0.1)
    reported = apply_sensor_errors([8.0] * n + [0.01] * n, [0.0] * (2 * n), model,
                                   random.Random(4))

    assert all(r == 0.0 for r in reported[:n])
    assert all(r >= 0.0 for r in reported[n:])


# The existing localisation preprocessor rejects every missing and short return
@pytest.mark.parametrize('missing_return', ['zero', 'range_max'])
def test_preprocessor_rejects_missing(missing_return):
    model = _ms200(missing_return=missing_return, dropout_prob=0.3)
    (tx, ty, tz), (_, _, yaw) = lidar_mount(load_sensor_config())
    angles = beam_angles(model.beams)
    ideal = simulate_ranges(lidar_world_pose((0.0, -1.15, math.pi / 2), (tx, ty), yaw),
                            model.beams, ARENA, model.range_max)
    ideal[0] = 0.05
    reported = apply_sensor_errors(ideal, angles, model, random.Random(5))

    kept = preprocess_scan(
        ranges=reported,
        angle_min=-math.pi,
        angle_increment=2.0 * math.pi / model.beams,
        lidar_translation_m=(tx, ty, tz),
        lidar_yaw_rad=yaw,
        usable_sector_deg=(-180.0, 180.0),
        range_min=model.range_min,
        range_max=model.range_max,
    )
    valid = [r for r in reported if model.range_min < r < model.range_max]

    assert reported.count(model.missing_value) > 0
    assert len(kept) == len(valid)


# Errors only change ranges: beam angles, and hence the mounting convention, stay put
def test_errors_keep_beam_geometry():
    heading = 0.4
    c, s = math.cos(heading), math.sin(heading)
    wall = [((0.5 * c + 0.3 * s, 0.5 * s - 0.3 * c), (0.5 * c - 0.3 * s, 0.5 * s + 0.3 * c))]
    (tx, ty, _), (_, _, yaw) = lidar_mount(load_sensor_config())
    model = _ms200(dropout_prob=0.0)
    ideal = simulate_ranges(lidar_world_pose((0.0, 0.0, heading), (tx, ty), yaw),
                            model.beams, wall, model.range_max)
    reported = apply_sensor_errors(ideal, beam_angles(model.beams), model, random.Random(6))

    assert len(reported) == model.beams
    assert reported[180] == pytest.approx(0.5 - tx, abs=0.06)
    assert [r == 0.0 for r in reported] == [r >= model.range_max for r in ideal]


@pytest.mark.parametrize('fields', [
    {'beams': 0},
    {'beams': 1.5},
    {'rate_hz': 0.0},
    {'rate_hz': math.inf},
    {'range_min': -0.1},
    {'range_min': 8.0, 'range_max': 8.0},
    {'range_max': math.nan},
    {'missing_return': 'inf'},
    {'noise_std_m': -0.01},
    {'dropout_prob': 1.5},
    {'dropout_prob': -0.1},
    {'range_quantum_m': -0.001},
    {'blind_sectors_deg': ((10.0, -10.0),)},
    {'blind_sectors_deg': ((-190.0, 0.0),)},
])
def test_invalid_scan_model(fields):
    with pytest.raises(ValueError):
        ScanModel(**fields)


def test_invalid_error_inputs():
    with pytest.raises(ValueError):
        blind_sectors([10.0])
    with pytest.raises(ValueError):
        apply_sensor_errors([1.0], [], ScanModel())
    with pytest.raises(ValueError):
        apply_sensor_errors([1.0], [0.0], ScanModel(noise_std_m=0.01))
