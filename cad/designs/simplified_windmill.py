from build123d import *
from caad import Constrained, regions

with BuildPart() as simplified_windmill:
    # Fusion: Sketch1
    with BuildSketch(Plane.XY, mode=Mode.PRIVATE) as sk1:
        with Constrained() as c:
            circle1 = c.circle((0, 0), 6.5)
            circle2 = c.circle((0, 0), 42.5)
            arc1 = c.arc((-25.09077249, 164.927927259), (0, 0), (84.006304243, 38.719385938))
            circle3 = c.circle((0, 0), 47.5)
            circle4 = c.circle((0, 0), 92.5)
            arc2 = c.arc((-25.09077249, 164.927927259), (4.91106316, -4.258105052), (86.064484844, 33.899180647))
            circle5 = c.circle((0, 0), 2.9)
            pattern1 = c.circular_pattern([arc1, arc2], 4, circle1.center)
            point1 = c.point(0, 0)
            c.diameter(circle2, 85)
            c.diameter(circle4, 185)
            c.diameter(circle3, 95)
            c.diameter(circle1, 13)
            c.radius(arc1, 166.825561752)
            c.diameter(circle5, 5.8)
            c.coincident(circle2.center, point1)
            c.coincident(circle4.center, circle2.center)
            c.coincident(circle3.center, circle2.center)
            c.on(arc1.end, circle4)
            c.coincident(arc1.start, circle2.center)
            c.coincident(circle1.center, circle2.center)
            c.on(arc2.end, circle4)
            c.on(arc2.start, circle1)
            c.coincident(c.origin, circle3.center)
            c.coincident(circle5.center, pattern1[2][0].start)

    # Fusion: Extrude1
    extrude(regions(sk1, [circle1, arc1, circle5, pattern1[2][0], (3, -3)], [circle1, circle2, arc1, arc2, (34, 6)], [circle1, arc1, circle5, pattern1[0][0], (3, 3)], [circle1, circle2, pattern1[2][0], pattern1[2][1], (6, -34)], [circle1, circle5, pattern1[1][0], pattern1[2][0], (-3, -3)], [circle2, circle3, arc2, pattern1[2][0], (40, -20)], [circle2, arc1, circle3, arc2, (45, 10)], [circle1, circle2, pattern1[0][0], pattern1[0][1], (-6, 34)], [circle2, arc1, circle3, pattern1[0][1], (20, 40)], [circle2, circle3, pattern1[2][0], pattern1[2][1], (10, -45)], [arc1, circle3, circle4, arc2, (68, 22)], [circle1, circle5, pattern1[0][0], pattern1[1][0], (-3, 3)], [circle2, circle3, pattern1[0][0], pattern1[0][1], (-10, 45)], [circle1, circle2, pattern1[1][0], pattern1[1][1], (-34, -6)], [circle2, circle3, pattern1[1][0], pattern1[2][1], (-20, -40)], [circle3, circle4, pattern1[2][0], pattern1[2][1], (22, -68)], [circle2, circle3, pattern1[0][0], pattern1[1][1], (-40, 20)], [circle3, circle4, pattern1[0][0], pattern1[0][1], (-22, 68)], [circle2, circle3, pattern1[1][0], pattern1[1][1], (-45, -10)], [circle3, circle4, pattern1[1][0], pattern1[1][1], (-68, -22)]), amount=30)

