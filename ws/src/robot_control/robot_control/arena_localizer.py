#!/usr/bin/env python3
"""arena_localizer -- where the robot is in the arena, from the lidar and wheels.

Wheel odometry alone drifts: mecanum wheels slip, and every error in heading
bends the whole path after it. This node keeps correcting the odometry by
checking each lidar scan against the arena walls. See arena_filter.py for how.

It assumes a match start: the robot against the middle of our own wall,
facing into the arena. Place it there before starting this node. The lidar
cannot tell the four walls apart, so a wrong start is not recovered from.

    subscribes  /scan   /odom
    publishes   /arena_pose       PoseWithCovarianceStamped, frame "map"
                /arena_particles  PoseArray, every 3rd particle, for viewers
                /arena            PolygonStamped, the walls, latched
    broadcasts  map -> odom TF

Arena frame: our wall runs along y = 0 from x = 0 to x = arena_size, and the
robot starts at (arena_size / 2, start_y) facing +y (90 degrees).

Run it:   ros2 run robot_control arena_localizer
Mock arena (2 m):  ros2 run robot_control arena_localizer --ros-args -p arena_size:=2.0
Watch it: ros2 run robot_bringup arena_viewer
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import (Point32, Pose, PoseArray, PoseWithCovarianceStamped,
                               PolygonStamped, TransformStamped)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from robot_control.arena_filter import ArenaFilter
from robot_control.util import yaw_from_quaternion, angle_diff


class ArenaLocalizer(Node):

    def __init__(self):
        super().__init__('arena_localizer')

        self.declare_parameter('arena_size', 2.5)        # m, inside the walls
        size = self.get_parameter('arena_size').value
        # The start defaults depend on the arena size, so declare them after it.
        self.declare_parameter('start_x', size / 2.0)    # m, middle of our wall
        self.declare_parameter('start_y', 0.10)          # m, half our 200 mm chassis
        self.declare_parameter('start_heading_deg', 90.0)  # facing into the arena
        self.declare_parameter('particles', 300)
        self.declare_parameter('beams', 90)              # use this many beams per scan
        self.declare_parameter('min_range', 0.15)        # m, ignore our own body
        self.declare_parameter('sigma_hit', 0.03)        # m, how close counts as on a wall
        self.declare_parameter('outlier_weight', 0.1)    # tolerance of non-wall points
        self.declare_parameter('beam_weight', 25.0)      # how hard each scan pulls
        self.declare_parameter('trans_noise', 0.05)      # odometry error, fraction
        self.declare_parameter('rot_noise', 0.05)        # odometry error, fraction
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')

        p = lambda name: self.get_parameter(name).value
        self.size = size
        self.beams = p('beams')
        self.min_range = p('min_range')
        self.max_range = size * math.sqrt(2.0) + 0.3     # anything further is outside
        self.map_frame = p('map_frame')
        self.odom_frame = p('odom_frame')

        self.filter = ArenaFilter(
            size, particles=p('particles'), sigma_hit=p('sigma_hit'),
            outlier_weight=p('outlier_weight'), beam_weight=p('beam_weight'),
            trans_noise=p('trans_noise'), rot_noise=p('rot_noise'))
        self.start = (p('start_x'), p('start_y'), math.radians(p('start_heading_deg')))
        self.filter.reset(*self.start)

        self.odom = None          # latest odometry pose (x, y, th)
        self.odom_used = None     # odometry pose at the last filter update
        self.last_good = None     # when the scan last matched the walls well

        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        # Sensor QoS (best effort) hears every /scan publisher, reliable or not.
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'arena_pose', 10)
        self.cloud_pub = self.create_publisher(PoseArray, 'arena_particles', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.arena_pub = self.create_publisher(PolygonStamped, 'arena', latched)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.publish_arena()

        self.get_logger().info(
            'arena %.2f m square, starting at x %.2f y %.2f heading %.0f deg'
            % (size, self.start[0], self.start[1], math.degrees(self.start[2])))

    # ------------------------------------------------------------------ input

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    def on_scan(self, msg: LaserScan):
        if self.odom is None:
            return                         # no odometry yet: nothing to anchor to

        # 1. Move the particles by what the wheels say happened since last time.
        if self.odom_used is not None:
            dx, dy, dth = _relative(self.odom_used, self.odom)
            if math.hypot(dx, dy) > 0.5 or abs(dth) > 1.0:
                # Odometry jumped, e.g. the board was reset and started again
                # from zero. That is not a real move, so don't apply it.
                self.get_logger().warn('odometry jumped; ignoring that step')
            else:
                self.filter.predict(dx, dy, dth)
        self.odom_used = self.odom

        # 2. Score them against the scan.
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        ok = (np.isfinite(ranges) & (ranges > max(msg.range_min, self.min_range))
              & (ranges < min(msg.range_max, self.max_range)))
        ranges, angles = ranges[ok], angles[ok]
        if len(ranges) >= 10:
            step = max(1, len(ranges) // self.beams)
            match = self.filter.correct(angles[::step], ranges[::step])
            self.check_match(match)

        self.publish(msg.header.stamp)

    def check_match(self, match):
        """Warn if the scan has stopped looking like the arena for a while."""
        now = self.get_clock().now()
        if match >= 0.3 or self.last_good is None:
            self.last_good = now
        elif (now - self.last_good).nanoseconds > 3e9:
            self.get_logger().warn(
                'only %.0f%% of lidar points are on a wall: is arena_size right '
                '(%.2f m), and did the robot start against the middle of a wall?'
                % (match * 100, self.size), throttle_duration_sec=5.0)

    # ----------------------------------------------------------------- output

    def publish(self, stamp):
        x, y, th, sd_x, sd_y, sd_th = self.filter.estimate()

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(th / 2.0)
        msg.pose.pose.orientation.w = math.cos(th / 2.0)
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = sd_x ** 2, sd_y ** 2, sd_th ** 2
        msg.pose.covariance = cov
        self.pose_pub.publish(msg)

        cloud = PoseArray()
        cloud.header = msg.header
        f = self.filter
        for i in range(0, f.n, 3):
            pose = Pose()
            pose.position.x = float(f.x[i])
            pose.position.y = float(f.y[i])
            pose.orientation.z = math.sin(float(f.th[i]) / 2.0)
            pose.orientation.w = math.cos(float(f.th[i]) / 2.0)
            cloud.poses.append(pose)
        self.cloud_pub.publish(cloud)

        # map -> odom: the correction that turns odometry into arena coordinates.
        ox, oy, oth = self.odom_used
        cth = th - oth
        c, s = math.cos(cth), math.sin(cth)
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.odom_frame
        tf.transform.translation.x = x - (c * ox - s * oy)
        tf.transform.translation.y = y - (s * ox + c * oy)
        tf.transform.rotation.z = math.sin(cth / 2.0)
        tf.transform.rotation.w = math.cos(cth / 2.0)
        self.tf_broadcaster.sendTransform(tf)

    def publish_arena(self):
        msg = PolygonStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        s = float(self.size)
        for x, y in ((0.0, 0.0), (s, 0.0), (s, s), (0.0, s)):
            msg.polygon.points.append(Point32(x=x, y=y, z=0.0))
        self.arena_pub.publish(msg)


def _relative(a, b):
    """Pose b as seen from pose a: the move from a to b in a's own frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    wx, wy = b[0] - a[0], b[1] - a[1]
    return c * wx + s * wy, -s * wx + c * wy, angle_diff(b[2], a[2])


def main(args=None):
    rclpy.init(args=args)
    node = ArenaLocalizer()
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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
