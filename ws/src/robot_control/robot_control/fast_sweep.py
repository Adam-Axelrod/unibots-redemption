#!/usr/bin/env python3
"""fast_sweep -- the sweep_planner lawnmower pattern, at the robot's top speed.

Same lanes, same turns as sweep_planner. The differences:

  - Drives at 1.0 m/s, the firmware's top wheel speed (MAX_WHEEL_SPEED_MPS in
    firmware/main/config.h). Asking for more does nothing: the board scales it
    down.
  - Brakes as a wall gets close. The lidar only updates every 80 ms, and at
    1 m/s the robot covers 8 cm between scans, so it cannot hold full speed
    right up to wall_margin and stop in time.
  - Eases off at the end of each turn. Odometry arrives at 20 Hz, so a fast
    turn at full rate would overshoot the target and swing back and forth.

Run it:   ros2 run robot_control fast_sweep
Gentler:  ros2 run robot_control fast_sweep --ros-args -p speed:=0.6
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist

from robot_control.sweep_planner import SweepPlanner


class FastSweep(SweepPlanner):

    DEFAULTS = {
        **SweepPlanner.DEFAULTS,
        'speed': 1.0,           # m/s along a lane: the firmware's maximum
        'turn_speed': 4.0,      # rad/s at most. The chassis could do ~8.7
        'wall_margin': 0.45,    # stop this far off a wall: more room to brake
        'brake_gain': 1.5,      # 1/s: forward speed = gain x distance to margin
        'min_speed': 0.15,      # m/s: crawl the last bit rather than stall
        'turn_gain': 4.0,       # 1/s: turn rate = gain x angle still to go
        'min_turn_speed': 0.5,  # rad/s: finish the turn without stalling
    }

    def __init__(self):
        super().__init__('fast_sweep')
        self.brake_gain = self.get_parameter('brake_gain').value
        self.min_speed = self.get_parameter('min_speed').value
        self.turn_gain = self.get_parameter('turn_gain').value
        self.min_turn_speed = self.get_parameter('min_turn_speed').value
        self.get_logger().info(
            'fast sweep -- up to %.2f m/s, %.1f rad/s' % (self.speed, self.turn_speed))

    def _forward_speed(self):
        room = self.front - self.wall_margin           # metres left to brake in
        return max(self.min_speed, min(self.speed, self.brake_gain * room))

    def _turn_rate(self, error):
        return max(self.min_turn_speed, min(self.turn_speed, self.turn_gain * abs(error)))


def main(args=None):
    rclpy.init(args=args)
    node = FastSweep()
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
        # After Ctrl-C the context is already gone and the 0.5 s command
        # watchdog in the sim and the ESP32 firmware stops the robot. See CLAUDE.md.
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
