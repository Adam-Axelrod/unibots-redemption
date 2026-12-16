
# ws/src/robot_sim/test/test_collision.py

import math

import pytest

from robot_sim.collision import (
    collides_with_segments,
    footprint_corners,
    footprint_segments,
    footprint_within_bounds,
    motion_collides,
    rectangles_overlap,
)


FOOTPRINT = (0.200, 0.200)
HOME_WALL = [((-1.25, -1.25), (1.25, -1.25))]
START = (0.0, -1.15, math.pi / 2.0)


# The corners follow the robot orientation
def test_rotated_corners():
    corners = footprint_corners((0.0, 0.0, math.pi / 4.0), FOOTPRINT)

    assert max(x for x, _ in corners) == pytest.approx(math.sqrt(2) * 0.1)
    assert min(y for _, y in corners) == pytest.approx(-math.sqrt(2) * 0.1)


# Exact edge contact is permitted
def test_touching_home_wall():
    assert not collides_with_segments(START, FOOTPRINT, HOME_WALL)


# Driving into the home wall is blocked
def test_reverse_into_wall():
    pose = (0.0, -1.151, math.pi / 2.0)

    assert collides_with_segments(pose, FOOTPRINT, HOME_WALL)


# Driving away from the home wall is permitted
def test_forward_from_wall():
    end = (0.0, -1.14, math.pi / 2.0)

    assert not motion_collides(START, end, FOOTPRINT, HOME_WALL)


# Sliding along the wall is permitted
def test_slide_along_wall():
    end = (0.2, -1.15, math.pi / 2.0)

    assert not motion_collides(START, end, FOOTPRINT, HOME_WALL)


# Turning at the home wall cannot push a corner through it
def test_turn_into_home_wall():
    end = (0.0, -1.15, math.pi / 2.0 + 0.15)

    assert motion_collides(START, end, FOOTPRINT, HOME_WALL)


# Rotation in free space is permitted
def test_rotation_in_open_space():
    assert not motion_collides(
        (0.0, 0.0, 0.0),
        (0.0, 0.0, math.pi / 2),
        FOOTPRINT,
        HOME_WALL,
    )


# An obstacle can intersect a corner without touching the centre
def test_corner_collision():
    obstacle = [((0.13, -0.02), (0.13, 0.02))]

    assert collides_with_segments(
        (0.0, 0.0, math.pi / 4),
        FOOTPRINT,
        obstacle,
    )
    assert not collides_with_segments(
        (0.0, 0.0, 0.0),
        FOOTPRINT,
        obstacle,
    )


# A segment along the rectangle boundary is only touching
def test_boundary_overlap():
    segment = [((0.10, -1.0), (0.10, 1.0))]

    assert not collides_with_segments(
        (0.0, 0.0, 0.0),
        FOOTPRINT,
        segment,
    )


# A short obstacle inside the robot footprint is detected
def test_segment_inside_footprint():
    obstacle = [((-0.02, 0.01), (0.02, 0.01))]

    assert collides_with_segments(
        (0.0, 0.0, 0.0),
        FOOTPRINT,
        obstacle,
    )


# A long motion cannot jump across a thin wall
def test_thin_wall_tunnelling():
    wall = [((0.0, -1.0), (0.0, 1.0))]

    assert motion_collides(
        (-0.5, 0.0, 0.0),
        (0.5, 0.0, 0.0),
        FOOTPRINT,
        wall,
    )


# Intermediate rotation can collide even if both endpoints are clear
def test_rotation_sweeps_corner_into_wall():
    wall = [((-1.0, -0.11), (1.0, -0.11))]
    start = (0.0, 0.0, 0.0)
    end = (0.0, 0.0, math.pi / 2.0)

    assert not collides_with_segments(start, FOOTPRINT, wall)
    assert not collides_with_segments(end, FOOTPRINT, wall)
    assert motion_collides(start, end, FOOTPRINT, wall)


# Invalid dimensions and step size are rejected
def test_invalid_geometry():
    with pytest.raises(ValueError):
        collides_with_segments((0, 0, 0), (0, 0.2), HOME_WALL)

    with pytest.raises(ValueError):
        motion_collides(
            START,
            START,
            FOOTPRINT,
            HOME_WALL,
            max_corner_step_m=0,
        )


# --- body-to-body checks ---

# The segment test misses a body exactly on top of another; the SAT test does not
def test_coincident_bodies_need_sat():
    pose = (0.3, 0.2, 0.4)

    assert not collides_with_segments(pose, FOOTPRINT, footprint_segments(pose, FOOTPRINT))
    assert rectangles_overlap(pose, FOOTPRINT, pose, FOOTPRINT)


# A small body wholly inside a larger one has no crossing edges but still overlaps
def test_contained_body_overlaps():
    big, small = (0.0, 0.0, 0.3), (0.01, -0.02, 1.1)

    assert not collides_with_segments(small, (0.05, 0.05), footprint_segments(big, FOOTPRINT))
    assert rectangles_overlap(big, FOOTPRINT, small, (0.05, 0.05))
    assert rectangles_overlap(small, (0.05, 0.05), big, FOOTPRINT)


@pytest.mark.parametrize('gap, overlaps', [(0.0, False), (1e-6, False), (-1e-6, True)])
def test_face_contact_and_grazing(gap, overlaps):
    a = (0.0, 0.0, 0.0)
    b = (0.2 + gap, 0.05, 0.0)

    assert rectangles_overlap(a, FOOTPRINT, b, FOOTPRINT) is overlaps


# A diamond's corner just short of, touching and past a face
@pytest.mark.parametrize('gap, overlaps', [(1e-4, False), (0.0, False), (-1e-4, True)])
def test_rotated_corner_contact(gap, overlaps):
    diamond_half = math.sqrt(2) * 0.1
    b = (0.1 + diamond_half + gap, 0.0, math.pi / 4.0)

    assert rectangles_overlap((0.0, 0.0, 0.0), FOOTPRINT, b, FOOTPRINT) is overlaps


# Corners overlapping diagonally are found, even when no corner lies inside the other
def test_crossed_bodies_overlap():
    long_thin = (0.6, 0.02)

    assert rectangles_overlap((0, 0, 0), long_thin, (0, 0, math.pi / 2.0), long_thin)
    assert not rectangles_overlap((0, 0, 0), long_thin, (0.0, 0.4, math.pi / 2.0), long_thin)


@pytest.mark.parametrize('pose, inside', [
    ((0.0, -1.15, math.pi / 2.0), True),
    ((0.0, -1.151, math.pi / 2.0), False),
    ((1.15, 1.15, 0.0), True),
    ((1.12, 1.12, math.pi / 4.0), False),
    ((5.0, 5.0, 0.0), False),
])
def test_within_bounds(pose, inside):
    assert footprint_within_bounds(pose, FOOTPRINT, (-1.25, -1.25, 1.25, 1.25)) is inside


# A fast move straight through another body is caught by the swept substeps
def test_body_tunnelling():
    body = [((0.0, 0.0, 0.3), FOOTPRINT)]

    assert not rectangles_overlap((-0.5, 0, 0), FOOTPRINT, *body[0])
    assert not rectangles_overlap((0.5, 0, 0), FOOTPRINT, *body[0])
    assert motion_collides((-0.5, 0, 0), (0.5, 0, 0), FOOTPRINT, [], bodies=body)


# Sliding past with faces in contact is allowed; one millimetre closer is not
def test_slide_past_body():
    body = [((0.0, 0.0, 0.0), FOOTPRINT)]

    assert not motion_collides((-0.5, 0.2, 0), (0.5, 0.2, 0), FOOTPRINT, [], bodies=body)
    assert motion_collides((-0.5, 0.199, 0), (0.5, 0.199, 0), FOOTPRINT, [], bodies=body)


# Without bodies the swept check is the wall-only check it always was
def test_no_bodies_unchanged():
    moves = [(START, (0.0, -1.16, math.pi / 2.0)), (START, (0.0, -1.0, 2.0)),
             ((0, 0, 0), (0.1, 0.1, 1.0))]

    for start, end in moves:
        assert (motion_collides(start, end, FOOTPRINT, HOME_WALL, bodies=())
                == motion_collides(start, end, FOOTPRINT, HOME_WALL))
