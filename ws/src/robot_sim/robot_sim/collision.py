
# ws/src/robot_sim/robot_sim/collision.py

import math


# Return the footprint corners in world coordinates
def footprint_corners(pose, footprint_m):
    x, y, yaw = pose
    length, width = footprint_m
    hx, hy = length / 2.0, width / 2.0
    c, s = math.cos(yaw), math.sin(yaw)

    return [
        (x + c * dx - s * dy, y + s * dx + c * dy)
        for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))
    ]


# Return the four edges of the footprint outline in world coordinates
def footprint_segments(pose, footprint_m):
    corners = footprint_corners(pose, footprint_m)
    return [(corners[i], corners[(i + 1) % 4]) for i in range(4)]


# Separating-axis test for two oriented rectangles; touching is not an overlap
def rectangles_overlap(pose_a, footprint_a, pose_b, footprint_b, tolerance_m=1e-9):
    corners_a = footprint_corners(pose_a, footprint_a)
    corners_b = footprint_corners(pose_b, footprint_b)

    for yaw in (pose_a[2], pose_b[2]):
        for axis in ((math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))):
            proj_a = [axis[0] * x + axis[1] * y for x, y in corners_a]
            proj_b = [axis[0] * x + axis[1] * y for x, y in corners_b]
            if (min(max(proj_a), max(proj_b)) - max(min(proj_a), min(proj_b))
                    <= tolerance_m):
                return False

    return True


# Check every footprint corner lies within axis-aligned bounds (x_min, y_min, x_max, y_max)
def footprint_within_bounds(pose, footprint_m, bounds, tolerance_m=1e-9):
    x_min, y_min, x_max, y_max = bounds
    return all(
        x_min - tolerance_m <= x <= x_max + tolerance_m
        and y_min - tolerance_m <= y <= y_max + tolerance_m
        for x, y in footprint_corners(pose, footprint_m)
    )


# Detect whether a segment crosses the interior of an axis-aligned rectangle
def _segment_in_rectangle(a, b, hx, hy):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    t_min, t_max = 0.0, 1.0

    for pos, delta, half in ((ax, dx, hx), (ay, dy, hy)):
        if abs(delta) < 1e-15:
            if abs(pos) >= half:
                return False
            continue

        t1, t2 = (-half - pos) / delta, (half - pos) / delta
        t_min = max(t_min, min(t1, t2))
        t_max = min(t_max, max(t1, t2))

        if t_min >= t_max:
            return False

    return t_min < t_max


# Test an oriented footprint against the environment line segments
def collides_with_segments(pose, footprint_m, segments, tolerance_m=1e-9):
    x, y, yaw = pose
    length, width = footprint_m

    if length <= 0 or width <= 0:
        raise ValueError('footprint dimensions must be positive')
    if tolerance_m < 0:
        raise ValueError('tolerance_m must be non-negative')

    hx = max(0.0, length / 2.0 - tolerance_m)
    hy = max(0.0, width / 2.0 - tolerance_m)
    c, s = math.cos(yaw), math.sin(yaw)

    # Transform segments into the robot frame
    for a, b in segments:
        local_a = (
            c * (a[0] - x) + s * (a[1] - y),
            -s * (a[0] - x) + c * (a[1] - y),
        )
        local_b = (
            c * (b[0] - x) + s * (b[1] - y),
            -s * (b[0] - x) + c * (b[1] - y),
        )

        if _segment_in_rectangle(local_a, local_b, hx, hy):
            return True

    return False


# Check intermediate poses to avoid stepping through a thin wall or another body
# Bodies are (pose, footprint) rectangles held fixed for the whole move.
def motion_collides(
    start_pose,
    end_pose,
    footprint_m,
    segments,
    max_corner_step_m=0.01,
    bodies=(),
):
    if max_corner_step_m <= 0:
        raise ValueError('max_corner_step_m must be positive')

    x0, y0, yaw0 = start_pose
    x1, y1, yaw1 = end_pose

    delta_yaw = math.atan2(
        math.sin(yaw1 - yaw0),
        math.cos(yaw1 - yaw0),
    )

    length, width = footprint_m
    corner_radius = math.hypot(length, width) / 2.0

    path_length = (
        math.hypot(x1 - x0, y1 - y0)
        + corner_radius * abs(delta_yaw)
    )
    steps = max(1, math.ceil(path_length / max_corner_step_m))

    for i in range(steps + 1):
        t = i / steps

        pose = (
            x0 + t * (x1 - x0),
            y0 + t * (y1 - y0),
            yaw0 + t * delta_yaw,
        )

        if collides_with_segments(pose, footprint_m, segments):
            return True
        if any(rectangles_overlap(pose, footprint_m, body_pose, body_footprint)
               for body_pose, body_footprint in bodies):
            return True

    return False
