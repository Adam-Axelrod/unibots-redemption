#!/usr/bin/env python3
"""sim_node -- a 2D stand-in for the real robot.

It speaks exactly the same ROS topics as the hardware, so any node you write
against the simulator runs unchanged on the real car:

    subscribes  /cmd_vel   geometry_msgs/Twist     (your commands)
    publishes   /scan      sensor_msgs/LaserScan   (simulated lidar)
    publishes   /odom      nav_msgs/Odometry       (where the robot thinks it is)
    publishes   /sim/ground_truth  nav_msgs/Odometry  (simulation only: the true
                                   pose in the map frame, for scoring; no
                                   robot node may use it)
    broadcasts  odom -> base_footprint TF

There is no physics engine. The robot is a square footprint that integrates the
velocity you command, and the lidar is a raycast against line segments from its
configured mounting (localisation/config/sensors.yaml). That is enough
to test driving patterns, and it runs anywhere Python runs.

In the competition arena, up to three opponents (opponent_count) start against
the other walls and drive randomly (robot_sim/dynamics.py). The lidar sees
them; nothing else is told where they are.

Run it:   ros2 launch robot_bringup sim.launch.py
Watch it: http://localhost:8080
"""
import math
import random

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from localisation.frames import load_arena_frame
from localisation.sensors import lidar_mount, load_sensor_config
from robot_sim import world as world_lib
from robot_sim.collision import collides_with_segments, motion_collides
from robot_sim.dynamics import (
    OpponentConfig, arena_bounds, integrate_pose, opponent_segments, spawn_opponents,
    step_opponents)
from robot_sim.lidar import (
    ScanModel, apply_sensor_errors, beam_angles, blind_sectors, lidar_world_pose,
    simulate_ranges)
from robot_sim.viz_server import VizServer


def yaw_to_quaternion(yaw):
    """2D heading -> quaternion (only z and w are non-zero when rolling flat)."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def parse_start_override(x, y, yaw_deg, footprint, segments):
    """Map-frame start pose from three strings, or None if all are empty.

    The values are strings so that "not given" is an empty string rather than a
    magic number. Simulator-only: this moves ground truth, not the estimator.
    """
    given = [v.strip() for v in (x, y, yaw_deg)]
    if not any(given):
        return None
    if not all(given):
        raise ValueError('start_x_m, start_y_m and start_yaw_deg must be given together')
    try:
        sx, sy, syaw = (float(v) for v in given)
    except ValueError:
        raise ValueError(f'start override must be numeric, got {given}') from None
    if not all(math.isfinite(v) for v in (sx, sy, syaw)):
        raise ValueError(f'start override must be finite, got {given}')
    yaw = math.atan2(math.sin(math.radians(syaw)), math.cos(math.radians(syaw)))
    pose = (sx, sy, yaw)
    if collides_with_segments(pose, footprint, segments):
        raise ValueError(f'start override {given} puts the footprint into a wall')
    return pose


class SimNode(Node):

    def __init__(self):
        super().__init__('sim_node')

        # --- parameters (override: --ros-args -p world:=furnished_room) ---
        self.declare_parameter('world', 'empty_room')
        self.declare_parameter('rate', 20.0)           # Hz, physics
        # The scan model; the defaults are the ideal sensor, and
        # config/ms200.yaml is the realistic profile.
        self.declare_parameter('scan_rate', 20.0)      # Hz, /scan
        self.declare_parameter('scan_beams', 180)
        self.declare_parameter('scan_range_min', 0.05)
        self.declare_parameter('scan_range_max', 12.0)
        self.declare_parameter('scan_missing_return', 'range_max')  # or 'zero'
        self.declare_parameter('scan_noise_std_m', 0.0)
        self.declare_parameter('scan_dropout_prob', 0.0)
        # Flat [start, end, ...] in LiDAR-frame degrees
        self.declare_parameter('scan_blind_sectors_deg', [],
                               ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('scan_range_quantum_m', 0.0)
        self.declare_parameter('lidar_seed', 0)
        self.declare_parameter('cmd_timeout', 0.5)     # stop if commands stop
        self.declare_parameter('viz_port', 8080)
        self.declare_parameter('drive', 'mecanum')     # 'diff': wheels that cannot strafe
        # Optional start pose override, map frame; leave all three empty for
        # the world's own start.
        self.declare_parameter('start_x_m', '')
        self.declare_parameter('start_y_m', '')
        self.declare_parameter('start_yaw_deg', '')
        # Opponents: competition_arena only. Zero speed and turn rate keep them still.
        self.declare_parameter('opponent_count', 0)
        self.declare_parameter('opponent_seed', 0)
        self.declare_parameter('opponent_max_speed_m_s', 0.5)
        self.declare_parameter('opponent_max_turn_deg_s', 180.0)

        world_name = self.get_parameter('world').value
        self.rate = float(self.get_parameter('rate').value)
        if not (math.isfinite(self.rate) and self.rate > 0):
            raise ValueError(f'rate must be positive, got {self.rate}')
        self.scan_model = self._scan_model()
        self.beam_angles = beam_angles(self.scan_model.beams)
        # One generator for the whole run, so a seed fixes every scan's errors
        self.lidar_rng = random.Random(self.get_parameter('lidar_seed').value)
        self.ranges = []
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.strafe = self.get_parameter('drive').value != 'diff'

        # Footprint and lidar mounting come from the one shared sensor config.
        sensors = load_sensor_config()
        self.footprint = tuple(sensors['robot']['footprint_m'])
        self.lidar_frame = sensors['lidar']['frame_id']
        translation, (_, _, self.lidar_yaw) = lidar_mount(sensors)
        self.lidar_offset = translation[:2]

        self.world = world_lib.load(world_name)
        self.segments = self.world['segments']

        # --- robot state ---
        override = parse_start_override(
            self.get_parameter('start_x_m').value,
            self.get_parameter('start_y_m').value,
            self.get_parameter('start_yaw_deg').value,
            self.footprint, self.segments)
        self.x, self.y, self.theta = override or self.world['start']
        if override:
            self.get_logger().info(
                f'start override: x={self.x:.3f} m, y={self.y:.3f} m, '
                f'yaw={math.degrees(self.theta):.1f} deg')
        self.vx = self.vy = self.wz = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.trail = [(self.x, self.y)]
        self.collided = False
        self._spawn_opponents(world_name)

        # --- ROS interface: identical to the real robot ---
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        # The true pose, kept separate from /odom so /odom may one day drift
        self.truth_pub = self.create_publisher(Odometry, '/sim/ground_truth', 50)
        self.tf_broadcaster = TransformBroadcaster(self)

        # --- browser visualiser ---
        self.viz = VizServer(self.get_parameter('viz_port').value, self.world)
        self.viz.start()

        self.dt = 1.0 / self.rate
        self.create_timer(self.dt, self.step)
        # At equal rates each scan follows its physics step, as it always has
        self.scan_in_step = self.scan_model.rate_hz == self.rate
        if not self.scan_in_step:
            self.create_timer(1.0 / self.scan_model.rate_hz, self.publish_scan)

        self.get_logger().info(
            f"simulating '{world_name}' at {self.rate:.0f} Hz, "
            f'scan {self.scan_model.beams} beams at {self.scan_model.rate_hz:g} Hz, '
            f"{'mecanum' if self.strafe else 'diff'} drive -- "
            f'watch it at http://localhost:{self.get_parameter("viz_port").value}')

    def _spawn_opponents(self, world_name):
        value = self.get_parameter
        self.opponent_config = OpponentConfig(
            count=value('opponent_count').value,
            seed=value('opponent_seed').value,
            max_speed_m_s=float(value('opponent_max_speed_m_s').value),
            max_turn_rad_s=math.radians(float(value('opponent_max_turn_deg_s').value)),
        )
        self.opponents = []
        self.bounds = None
        if self.opponent_config.count == 0:
            return
        if world_name != 'competition_arena':
            raise ValueError('opponents need world:=competition_arena')
        arena = load_arena_frame()
        self.bounds = arena_bounds(arena)
        self.opponents = spawn_opponents(
            self.opponent_config, arena, self.segments,
            occupied=[((self.x, self.y, self.theta), self.footprint)])
        self.get_logger().info(
            f'{len(self.opponents)} opponents, seed {self.opponent_config.seed}, '
            f'up to {self.opponent_config.max_speed_m_s:g} m/s')

    def _scan_model(self):
        value = self.get_parameter
        return ScanModel(
            beams=value('scan_beams').value,
            rate_hz=float(value('scan_rate').value),
            range_min=float(value('scan_range_min').value),
            range_max=float(value('scan_range_max').value),
            missing_return=value('scan_missing_return').value,
            noise_std_m=float(value('scan_noise_std_m').value),
            dropout_prob=float(value('scan_dropout_prob').value),
            blind_sectors_deg=blind_sectors(value('scan_blind_sectors_deg').value),
            range_quantum_m=float(value('scan_range_quantum_m').value),
        )

    # ------------------------------------------------------------------ input

    def on_cmd_vel(self, msg: Twist):
        self.vx = msg.linear.x
        # Mecanum wheels can strafe sideways; ordinary wheels just ignore it.
        self.vy = msg.linear.y if self.strafe else 0.0
        self.wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def _browser_override(self):
        """Arrow-key driving from the web page, when there is no /cmd_vel."""
        cmd = self.viz.take_command()
        if cmd is not None:
            self.vx, self.vy, self.wz = cmd
            self.last_cmd_time = self.get_clock().now()

    # ------------------------------------------------------------- simulation

    def step(self):
        self._browser_override()
        # One stamp per step: truth at a scan's stamp is the latest truth at or before it
        stamp = self.get_clock().now().to_msg()

        # Safety: if nobody is commanding us, stop. The real robot does this too.
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if age > self.cmd_timeout:
            self.vx = self.vy = self.wz = 0.0

        # Integrate body velocities into the world frame (mecanum: vy is real).
        nx, ny, nt = integrate_pose((self.x, self.y, self.theta),
                                    self.vx, self.vy, self.wz, self.dt)

        # Collision: refuse the whole move, turn included, if the square
        # footprint would pass into a wall or an opponent on the way.
        bodies = [(o.pose, self.opponent_config.footprint_m) for o in self.opponents]
        if motion_collides((self.x, self.y, self.theta), (nx, ny, nt),
                           self.footprint, self.segments, bodies=bodies):
            if not self.collided:
                self.get_logger().warning(
                    f'collision: move refused at x={self.x:.3f} y={self.y:.3f} '
                    f'(a wall or an opponent is in the way)')
            self.collided = True
        else:
            self.x, self.y, self.theta = nx, ny, nt
            self.collided = False

        # Then each opponent, against the walls, us and each other
        if self.opponents:
            step_opponents(self.opponents, self.dt, self.opponent_config, self.segments,
                           self.bounds, [((self.x, self.y, self.theta), self.footprint)])

        if math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.05:
            self.trail.append((self.x, self.y))
            if len(self.trail) > 4000:
                self.trail.pop(0)

        if self.scan_in_step:
            self.publish_scan(stamp)
        self.publish_odom(stamp)
        self.publish_ground_truth(stamp)
        lidar = self._lidar_pose()
        self.viz.update({
            'x': self.x, 'y': self.y, 'theta': self.theta,
            'vx': self.vx, 'vy': self.vy, 'wz': self.wz,
            'collided': self.collided,
            'trail': self.trail,
            'footprint': self.footprint,
            'lidar': {'x': lidar[0], 'y': lidar[1], 'yaw': lidar[2]},
            'ranges': self.ranges,
            'angle_min': -math.pi,
            'angle_increment': 2.0 * math.pi / self.scan_model.beams,
            'opponents': [{'x': o.pose[0], 'y': o.pose[1], 'theta': o.pose[2],
                           'blocked': o.blocked} for o in self.opponents],
            'opponent_footprint': self.opponent_config.footprint_m,
        })

    # ----------------------------------------------------------------- output

    def _lidar_pose(self):
        return lidar_world_pose((self.x, self.y, self.theta),
                                self.lidar_offset, self.lidar_yaw)

    # A snapshot scan from the current pose: no rotation during the sweep yet.
    def publish_scan(self, stamp=None):
        model = self.scan_model
        scan = LaserScan()
        scan.header.stamp = stamp or self.get_clock().now().to_msg()
        scan.header.frame_id = self.lidar_frame
        scan.angle_min = -math.pi
        scan.angle_increment = 2.0 * math.pi / model.beams
        # The last beam, not a full turn: angle_max must match len(ranges).
        scan.angle_max = scan.angle_min + (model.beams - 1) * scan.angle_increment
        scan.range_min = model.range_min
        scan.range_max = model.range_max

        # Beam angles are relative to the lidar, which is mounted turned.
        segments = self.segments + opponent_segments(
            self.opponents, self.opponent_config.footprint_m)
        ideal = simulate_ranges(self._lidar_pose(), model.beams, segments,
                                model.range_max)
        self.ranges = apply_sensor_errors(ideal, self.beam_angles, model, self.lidar_rng)

        scan.ranges = self.ranges
        self.scan_pub.publish(scan)

    def _odometry(self, stamp, frame_id):
        qx, qy, qz, qw = yaw_to_quaternion(self.theta)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = frame_id
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.angular.z = self.wz
        return odom

    # The simulator's world frame is the map frame: the arena centre in competition_arena
    # Its twist is the commanded velocity, or zero while a collision blocks the move.
    def publish_ground_truth(self, stamp):
        truth = self._odometry(stamp, 'map')
        if self.collided:
            truth.twist.twist.linear.x = truth.twist.twist.linear.y = 0.0
            truth.twist.twist.angular.z = 0.0
        self.truth_pub.publish(truth)

    def publish_odom(self, now):
        qx, qy, qz, qw = yaw_to_quaternion(self.theta)
        self.odom_pub.publish(self._odometry(now, 'odom'))

        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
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
        node.viz.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
