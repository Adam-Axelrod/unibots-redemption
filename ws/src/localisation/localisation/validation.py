# ws/src/localisation/localisation/validation.py

"""Model-aware checks of a candidate pose against the known walls.

Pure geometry, no ROS and no optimisation: a candidate from the scan matcher is
checked, never moved. Each function answers one question:

- footprint_excess: does the robot's footprint at the candidate fit in the arena?
- classify_returns: along each usable beam, how does the measured range compare
  with the predicted range to the first wall? Short returns may be foreground
  objects; long returns contradict the candidate; missing returns are neutral.
- information_eigenvalues: how well do the wall-consistent returns constrain
  x, y and yaw locally?
- heading_ambiguous, within_motion_bounds: is the candidate reachable from the last
  accepted pose, and can a 90-degree-rotated pose still be ruled out?

Any covariance from the information matrix is an approximate local uncertainty
under an assumed range noise, not a calibrated posterior.
"""

import math
from dataclasses import dataclass, field

from localisation.scan_matcher import point_to_wall_jacobian


CONSISTENT, SHORT, LONG, MISSING = 'consistent', 'short', 'long', 'missing'


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# How far the footprint's furthest corner lies beyond the inner walls; negative is inside
def footprint_excess(pose, footprint_m, half_side_m):
    x, y, yaw = pose
    hx, hy = footprint_m[0] / 2.0, footprint_m[1] / 2.0
    c, s = math.cos(yaw), math.sin(yaw)
    return max(
        max(abs(x + c * dx - s * dy), abs(y + s * dx + c * dy))
        for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))
    ) - half_side_m


# The first wall along a ray: (range, wall name, unit normal), or (inf, None, None)
def ray_to_walls(origin, heading, walls):
    px, py = origin
    dx, dy = math.cos(heading), math.sin(heading)
    best = (math.inf, None, None)

    for name, ((x1, y1), (x2, y2)) in walls.items():
        sx, sy = x2 - x1, y2 - y1
        denom = sx * dy - sy * dx
        if abs(denom) < 1e-12:
            continue
        t = (-(x1 - px) * sy + sx * (y1 - py)) / denom
        u = (dx * (y1 - py) - dy * (x1 - px)) / denom
        if 0.0 <= t < best[0] and 0.0 <= u <= 1.0:
            length = math.hypot(sx, sy)
            best = (t, name, (-sy / length, sx / length))

    return best


@dataclass
class RangeCheck:
    counts: dict = field(default_factory=lambda: {CONSISTENT: 0, SHORT: 0, LONG: 0, MISSING: 0})
    # Wall-consistent returns: robot-frame point, the predicted wall's name and normal
    consistent: list = field(default_factory=list)

    @property
    def measured(self):
        return self.counts[CONSISTENT] + self.counts[SHORT] + self.counts[LONG]


# Compare every usable beam's range with the predicted first-wall range at the candidate
def classify_returns(
    pose,
    ranges,
    angle_min,
    angle_increment,
    range_min,
    range_max,
    lidar_translation_m,
    lidar_yaw_rad,
    usable_sector_deg,
    walls,
    tolerance_m,
    tolerance_per_m,
    max_incidence_deg,
):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = float(lidar_translation_m[0]), float(lidar_translation_m[1])
    origin = (x + c * dx - s * dy, y + s * dx + c * dy)
    sector_min, sector_max = (math.radians(float(v)) for v in usable_sector_deg)
    min_cos = math.cos(math.radians(max_incidence_deg))
    check = RangeCheck()

    for i, value in enumerate(ranges):
        # The same beam angles and sector as preprocess_scan
        angle = wrap(lidar_yaw_rad + angle_min + i * angle_increment)
        if not sector_min <= angle <= sector_max:
            continue

        distance = float(value)
        if not (math.isfinite(distance) and range_min < distance < range_max):
            check.counts[MISSING] += 1
            continue

        predicted, wall, normal = ray_to_walls(origin, yaw + angle, walls)
        if wall is None:
            check.counts[SHORT] += 1
            continue

        # A pose error along the wall normal changes the range by 1 / cos(incidence)
        direction = (math.cos(yaw + angle), math.sin(yaw + angle))
        incidence = max(abs(normal[0] * direction[0] + normal[1] * direction[1]), min_cos)
        tolerance = (tolerance_m + tolerance_per_m * predicted) / incidence
        error = distance - predicted

        if error < -tolerance:
            check.counts[SHORT] += 1
        elif error > tolerance:
            check.counts[LONG] += 1
        else:
            check.counts[CONSISTENT] += 1
            point = (dx + distance * math.cos(angle), dy + distance * math.sin(angle))
            check.consistent.append((point, wall, normal))

    return check


# Local information matrix from wall-consistent returns; yaw is scaled by length_m (m/rad)
def information_matrix(pose, consistent, length_m=1.0):
    yaw = pose[2]
    c, s = math.cos(yaw), math.sin(yaw)
    h = [[0.0] * 3 for _ in range(3)]

    for (px, py), _, (nx, ny) in consistent:
        rx, ry = c * px - s * py, s * px + c * py
        j0, j1, j2 = point_to_wall_jacobian(nx, ny, rx, ry)
        row = (j0, j1, j2 / length_m)
        for a in range(3):
            for b in range(3):
                h[a][b] += row[a] * row[b]

    return h


# Eigenvalues of a symmetric 3 x 3 matrix, ascending (closed form)
def symmetric_eigenvalues(m):
    p1 = m[0][1] ** 2 + m[0][2] ** 2 + m[1][2] ** 2
    q = (m[0][0] + m[1][1] + m[2][2]) / 3.0
    if p1 <= 1e-30 * max(1.0, q * q):
        return sorted((m[0][0], m[1][1], m[2][2]))
    p2 = sum((m[i][i] - q) ** 2 for i in range(3)) + 2.0 * p1
    p = math.sqrt(p2 / 6.0)
    b = [[(m[i][j] - (q if i == j else 0.0)) / p for j in range(3)] for i in range(3)]
    det_b = (b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1])
             - b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0])
             + b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0]))
    phi = math.acos(max(-1.0, min(1.0, det_b / 2.0))) / 3.0
    largest = q + 2.0 * p * math.cos(phi)
    smallest = q + 2.0 * p * math.cos(phi + 2.0 * math.pi / 3.0)
    return sorted((smallest, 3.0 * q - largest - smallest, largest))


# Approximate 1-sigma (x m, y m, yaw rad) from an unscaled information matrix, or None
def approximate_sigmas(h, range_sigma_m):
    a, b, c = h[0]
    _, e, f = h[1]
    i = h[2][2]
    det = a * (e * i - f * f) - b * (b * i - f * c) + c * (b * f - e * c)
    if det <= 1e-12:
        return None
    diagonal = ((e * i - f * f) / det, (a * i - c * c) / det, (a * e - b * b) / det)
    return tuple(range_sigma_m * math.sqrt(max(0.0, v)) for v in diagonal)


# Two supported walls that are not parallel, from counts of consistent returns per wall
def independent_walls(counts, walls, min_count):
    supported = [name for name, n in counts.items() if n >= min_count]
    for i, a in enumerate(supported):
        a1, a2 = walls[a]
        da = (a2[0] - a1[0], a2[1] - a1[1])
        for b in supported[i + 1:]:
            b1, b2 = walls[b]
            db = (b2[0] - b1[0], b2[1] - b1[1])
            norm = math.hypot(*da) * math.hypot(*db)
            if norm and abs(da[0] * db[0] + da[1] * db[1]) / norm < 0.9:
                return True
    return False


# The heading window since the last accepted pose reaches half the arena's 90-degree
# symmetry, or the gap is too long: a rotated pose can no longer be ruled out
def heading_ambiguous(gap_s, max_turn_rad_s, heading_tolerance_rad, max_gap_s):
    return gap_s > max_gap_s or max_turn_rad_s * gap_s + heading_tolerance_rad >= math.pi / 4.0


# Translation and heading change since the last accepted pose, and whether both are plausible
def within_motion_bounds(candidate, last_pose, gap_s, max_speed_m_s, max_turn_rad_s,
                         position_tolerance_m, heading_tolerance_rad):
    jump = math.hypot(candidate[0] - last_pose[0], candidate[1] - last_pose[1])
    turn = abs(wrap(candidate[2] - last_pose[2]))
    ok = (jump <= max_speed_m_s * gap_s + position_tolerance_m
          and turn <= max_turn_rad_s * gap_s + heading_tolerance_rad)
    return ok, jump, turn
