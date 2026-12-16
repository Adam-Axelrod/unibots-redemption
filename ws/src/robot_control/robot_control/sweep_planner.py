#!/usr/bin/env python3
"""sweep_planner -- cover a room with a back-and-forth "lawnmower" pattern.

The pattern, one lane at a time:

    drive forward until the lidar says a wall is close
    turn 90 deg, shift sideways by one lane width, turn 90 deg the same way
    drive back the other way, turning the opposite way at the next wall

It uses /scan to find the walls (so it does not need to know the room size in
advance) and /odom to measure turns and lane shifts.

Run it:   ros2 run robot_control sweep_planner
Watch it: http://localhost:8080
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from robot_control.lidar_mount import LidarMount
from robot_control.util import yaw_from_quaternion, angle_diff


class SweepPlanner(Node):

    # Parameter defaults. A subclass (see fast_sweep.py) overrides these.
    DEFAULTS = {
        'speed': 0.25,          # m/s along a lane
        'turn_speed': 0.8,      # rad/s
        'lane_width': 0.4,      # m between lanes
        'wall_margin': 0.35,    # stop this far off a wall
        'front_arc': 0.35,      # rad, width of "ahead"
    }

    def __init__(self, node_name='sweep_planner'):
        super().__init__(node_name)

        for name, value in self.DEFAULTS.items():
            self.declare_parameter(name, value)

        self.speed = self.get_parameter('speed').value
        self.turn_speed = self.get_parameter('turn_speed').value
        self.lane_width = self.get_parameter('lane_width').value
        self.wall_margin = self.get_parameter('wall_margin').value
        self.front_arc = self.get_parameter('front_arc').value

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        # Best effort hears the board's /scan whether it is sent best effort
        # or reliably; the default, reliable, would hear nothing from the first.
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.mount = LidarMount(self)    # which way the lidar faces on the robot

        self.pose = None
        self.front = math.inf            # metres to the nearest thing ahead
        self.state = 'lane'
        self.turn_sign = 1.0             # +1 = turn left at the wall, -1 = right
        self.anchor = None
        self.target_yaw = 0.0
        self.lanes_done = 0

        self.create_timer(0.05, self.tick)
        self.get_logger().info('sweeping -- lanes %.2f m apart' % self.lane_width)

    # ------------------------------------------------------------------ input

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))

    def on_scan(self, msg: LaserScan):
        """Nearest valid return within a narrow cone straight ahead."""
        yaw = self.mount.yaw(msg.header.frame_id)
        if yaw is None:
            return                        # not yet known which beams are ahead
        nearest = math.inf
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r >= msg.range_max:
                continue
            angle = angle_diff(msg.angle_min + i * msg.angle_increment + yaw, 0.0)
            if abs(angle) <= self.front_arc:      # angle 0 == straight ahead on the robot
                nearest = min(nearest, r)
        self.front = nearest

    # ----------------------------------------------------------- state machine

    def tick(self):
        if self.pose is None:
            return
        if self.mount.yaw() is None:
            # Not knowing which way the lidar faces, "ahead" means nothing.
            self.get_logger().warn('no base_footprint -> laser_frame transform -- '
                                   'is the launch file running?', throttle_duration_sec=2.0)
            self.pub.publish(Twist())
            return

        x, y, yaw = self.pose
        if self.anchor is None:
            self.anchor = self.pose

        cmd = Twist()

        if self.state == 'lane':
            # Drive down the lane until a wall shows up ahead.
            if self.front > self.wall_margin:
                cmd.linear.x = self._forward_speed()
            else:
                self.lanes_done += 1
                self.get_logger().info(f'wall reached, lane {self.lanes_done} done')
                self._begin_turn(yaw)
                self.state = 'turn_a'

        elif self.state == 'turn_a':
            if self._turning(yaw, cmd):
                self.anchor = self.pose
                self.state = 'shift'

        elif self.state == 'shift':
            # Sidestep by one lane width, then turn to face back down the room.
            moved = math.hypot(x - self.anchor[0], y - self.anchor[1])
            if moved < self.lane_width and self.front > self.wall_margin:
                cmd.linear.x = self._forward_speed()
            else:
                self._begin_turn(yaw)
                self.state = 'turn_b'

        elif self.state == 'turn_b':
            if self._turning(yaw, cmd):
                self.turn_sign *= -1.0       # next wall, turn the other way
                self.anchor = self.pose
                self.state = 'lane'

        self.pub.publish(cmd)

    def _begin_turn(self, yaw):
        self.target_yaw = yaw + self.turn_sign * math.pi / 2.0

    def _forward_speed(self):
        """How fast to drive forward right now. A subclass may slow near walls."""
        return self.speed

    def _turn_rate(self, error):
        """How fast to turn, given how far there is still to go (rad)."""
        return self.turn_speed

    def _turning(self, yaw, cmd):
        """Drive the turn; return True once we are pointing the right way."""
        error = angle_diff(self.target_yaw, yaw)
        if abs(error) > 0.03:
            cmd.angular.z = self._turn_rate(error) * (1.0 if error > 0 else -1.0)
            return False
        return True


def main(args=None):
    rclpy.init(args=args)
    node = SweepPlanner()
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
        # Only possible if we are exiting for our own reasons -- after Ctrl-C the
        # context is already gone and the 0.5 s command watchdog in the sim and
        # in the ESP32 firmware is what stops the robot. See CLAUDE.md.
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
