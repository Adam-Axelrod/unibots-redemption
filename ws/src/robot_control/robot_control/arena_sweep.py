#!/usr/bin/env python3
"""arena_sweep -- cover the whole arena in lanes, steering by arena position.

sweep_planner steers by "wall ahead, so turn". That gets stuck in corners:
after a turn there is a wall ahead again, so it turns again, forever. This
one plans the lanes in arena coordinates instead, using arena_localizer's
estimate, and drives from waypoint to waypoint:

    lanes run up and down the arena (along y), lane_width apart, starting
    from the lane nearest the robot and snaking across to one side, then
    back across to the other, over and over

    each lane is cut into waypoints every waypoint_spacing metres, so getting
    past a blocked spot costs a few centimetres of coverage, not a whole lane

    mecanum wheels: along a lane it faces where it is going and strafes to
    cancel any sideways error; between lanes it strafes across without turning

Collision avoidance (R10): it stops if anything is in the strip the robot is
about to sweep through: as wide as the robot plus side_clearance, reaching
front_clearance beyond its edge in the direction it is moving. If the way stays blocked, it steps
sideways towards the clearer side and tries again, then gives up on that
waypoint and moves on. Every waypoint also has a time limit, so nothing can
hold it up forever.

It needs arena_localizer running, and stops if /arena_pose goes quiet.

Run it:   ros2 run robot_control arena_localizer       (first)
          ros2 run robot_control arena_sweep
Mock arena: add --ros-args -p arena_size:=2.0 to both.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from sensor_msgs.msg import LaserScan

from robot_control.util import yaw_from_quaternion, angle_diff


def plan_lanes(size, margin, lane_width, spacing, start_x):
    """Waypoints (x, y) for one pass that snakes across every lane.

    Lanes run along y. The pass starts on the lane nearest start_x, goes up
    it, and snakes towards the nearer side wall, then comes back across the
    lanes it has not done yet. A second call with the lanes reversed covers
    the arena again the other way.
    """
    lo, hi = margin, size - margin
    count = max(1, int(round((hi - lo) / lane_width)) + 1)
    step = (hi - lo) / (count - 1) if count > 1 else 0.0
    xs = [lo + i * step for i in range(count)]

    first = min(range(count), key=lambda i: abs(xs[i] - start_x))
    toward_low = xs[first] - lo <= hi - xs[first]
    if toward_low:
        order = list(range(first, -1, -1)) + list(range(first + 1, count))
    else:
        order = list(range(first, count)) + list(range(first - 1, -1, -1))

    n_pts = max(2, int(math.ceil((hi - lo) / spacing)) + 1)
    ys = [lo + (hi - lo) * k / (n_pts - 1) for k in range(n_pts)]

    points, up = [], True
    for i in order:
        for y in (ys if up else ys[::-1]):
            points.append((xs[i], y))
        up = not up
    return points


class ArenaSweep(Node):

    def __init__(self):
        super().__init__('arena_sweep')

        self.declare_parameter('arena_size', 2.5)       # m, as given to arena_localizer
        self.declare_parameter('lane_width', 0.3)       # m between lanes: collector width
        self.declare_parameter('wall_margin', 0.25)     # m from a wall to the robot's centre
        self.declare_parameter('waypoint_spacing', 0.25)  # m between waypoints on a lane
        self.declare_parameter('speed', 0.3)            # m/s
        self.declare_parameter('turn_speed', 1.5)       # rad/s at most
        self.declare_parameter('robot_radius', 0.10)    # m: half our 200 mm chassis
        self.declare_parameter('front_clearance', 0.08)  # m: stop when something is this
                                                         # close to the side we're moving towards
        self.declare_parameter('side_clearance', 0.04)  # m: room to leave when passing things

        p = lambda name: self.get_parameter(name).value
        self.size = p('arena_size')
        self.lane_width = p('lane_width')
        self.margin = p('wall_margin')
        self.spacing = p('waypoint_spacing')
        self.speed = p('speed')
        self.turn_speed = p('turn_speed')
        self.radius = p('robot_radius')
        self.front_clearance = p('front_clearance')
        self.side_clearance = p('side_clearance')

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(
            PoseWithCovarianceStamped, 'arena_pose', self.on_pose, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

        self.pose = None
        self.pose_time = None
        self.scan = None
        self.route = []          # waypoints still to visit this pass
        self.passes = 0
        self.target = None       # current waypoint
        self.detour = None       # a sidestep point, when blocked
        self.detours = 0         # sidesteps tried for this waypoint
        self.deadline = None     # give up on this waypoint after this
        self.blocked_since = None

        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            'arena %.2f m, lanes %.2f m apart, waiting for /arena_pose'
            % (self.size, self.lane_width))

    # ------------------------------------------------------------------ input

    def on_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        self.pose_time = self.get_clock().now()

    def on_scan(self, msg: LaserScan):
        self.scan = msg

    # ------------------------------------------------------------ the driving

    def tick(self):
        cmd = Twist()
        if not self._pose_fresh():
            self.pub.publish(cmd)            # no position: stand still
            return

        if self.target is None:
            self._next_target()

        goal = self.detour or self.target
        x, y, th = self.pose
        dx, dy = goal[0] - x, goal[1] - y
        dist = math.hypot(dx, dy)

        if dist < 0.05 or self._now() > self.deadline:
            if self.detour:
                self.detour = None           # sidestepped: try the waypoint again
                self._set_deadline()
            else:
                if dist >= 0.05:
                    self.get_logger().info(
                        'gave up on waypoint (%.2f, %.2f): took too long' % goal)
                self._next_target()
            self.pub.publish(cmd)
            return

        # Along a lane, face where we are going. Moving across (to the next
        # lane, or sidestepping), keep facing the same way and strafe: with
        # mecanum wheels that is quicker than turning 90 degrees twice.
        along_lane = abs(dy) >= abs(dx) and dist > 0.15
        heading = math.atan2(dy, dx) if along_lane else th
        turn = angle_diff(heading, th)
        cmd.angular.z = max(-self.turn_speed, min(self.turn_speed, 2.5 * turn))

        if abs(turn) < 0.5:
            # Drive straight at the goal in the robot's own frame: forward, plus
            # strafing to cancel any sideways error. Slow down on arrival.
            v = min(self.speed, 1.5 * dist)
            c, s = math.cos(th), math.sin(th)
            fx, fy = (c * dx + s * dy) / dist, (-s * dx + c * dy) / dist
            vx, vy = v * fx, v * fy
            if self._blocked(math.atan2(vy, vx)):
                vx = vy = 0.0
                cmd.angular.z = 0.0
                self._handle_blocked()
            else:
                self.blocked_since = None
            cmd.linear.x, cmd.linear.y = vx, vy

        self.pub.publish(cmd)

    def _next_target(self):
        if not self.route:
            self.passes += 1
            x = self.pose[0]
            self.route = plan_lanes(self.size, self.margin, self.lane_width,
                                    self.spacing, x)
            self.get_logger().info('pass %d: %d waypoints' % (self.passes, len(self.route)))
        self.target = self.route.pop(0)
        self.detour = None
        self.detours = 0
        self.blocked_since = None
        self._set_deadline()

    def _set_deadline(self):
        # Generous: the trip at half speed, plus time to turn and dodge.
        far = math.hypot(self.target[0] - self.pose[0], self.target[1] - self.pose[1])
        self.deadline = self._now() + 2.0 * far / self.speed + 6.0

    # ------------------------------------------------------- collision avoidance

    def _blocked(self, direction):
        """Is anything in the strip the robot is about to sweep through?

        The strip runs from the robot's centre in the direction of motion, out
        to its edge plus front_clearance, and is as wide as the robot plus
        side_clearance each side. A cone would miss things beside the robot
        that it would clip while strafing past them.
        """
        scan = self.scan
        if scan is None:
            return False
        reach = self.radius + self.front_clearance
        half_width = self.radius + self.side_clearance
        c, s = math.cos(direction), math.sin(direction)
        for i, r in enumerate(scan.ranges):
            if not (scan.range_min < r < scan.range_max) or r < 0.05 or r > reach + half_width:
                continue
            a = scan.angle_min + i * scan.angle_increment
            px, py = r * math.cos(a), r * math.sin(a)
            along = px * c + py * s              # ahead of us, in the direction of motion
            across = -px * s + py * c            # to the side of that line
            if 0.0 < along < reach and abs(across) < half_width:
                return True
        return False

    def _nearest(self, direction, half_width):
        scan = self.scan
        if scan is None:
            return math.inf
        best = math.inf
        for i, r in enumerate(scan.ranges):
            if not (scan.range_min < r < scan.range_max) or r < 0.05:
                continue
            a = scan.angle_min + i * scan.angle_increment
            if abs(angle_diff(a, direction)) <= half_width:
                best = min(best, r)
        return best

    def _handle_blocked(self):
        now = self._now()
        if self.blocked_since is None:
            self.blocked_since = now
            return
        if now - self.blocked_since < 1.0:
            return                           # might just be passing: wait a moment
        self.blocked_since = None

        if self.detours >= 2 or self.detour is not None:
            self.get_logger().info('blocked: skipping waypoint (%.2f, %.2f)' % self.target)
            self._next_target()
            return

        # Step sideways towards whichever side has more room, staying in the arena.
        x, y, th = self.pose
        left = self._nearest(math.pi / 2, math.radians(40))
        right = self._nearest(-math.pi / 2, math.radians(40))
        side = math.pi / 2 if left >= right else -math.pi / 2
        step = 0.3
        lo, hi = self.margin, self.size - self.margin
        dx = max(lo, min(hi, x + step * math.cos(th + side)))
        dy = max(lo, min(hi, y + step * math.sin(th + side)))
        self.detour = (dx, dy)
        self.detours += 1
        self.deadline = now + 8.0
        self.get_logger().info('blocked: stepping %s' % ('left' if side > 0 else 'right'))

    # ------------------------------------------------------------- helpers

    def _pose_fresh(self):
        return (self.pose_time is not None
                and (self.get_clock().now() - self.pose_time).nanoseconds < 0.5e9)

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9


def main(args=None):
    rclpy.init(args=args)
    node = ArenaSweep()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C. rclpy's SIGINT handler shuts the context down before spin()
        # returns, so this arrives as ExternalShutdownException rather than
        # KeyboardInterrupt -- catching only the latter exits with a traceback.
        pass
    except Exception:
        # Ctrl-C can also land while spin() is setting up its next wait, and then
        # rclpy raises RCLError ("context is not valid") instead. Still a clean
        # shutdown. Any error while ROS is still up is a real bug: let it through.
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())        # always stop the robot on exit
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
