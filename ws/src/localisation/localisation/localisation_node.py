
# ws/src/localisation/localisation/localisation_node.py

import math
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from localisation.frames import load_arena_frame, load_match_config, match_pose
from localisation.sensors import load_sensor_config
from localisation.tracking import TrackState, load_localisation_config, track_scan, tracking_setup


# Convert configured planar uncertainty into a ROS covariance matrix
def pose_covariance(arena, config):
    sigma = config['initial_pose_sigma']

    forward_var = float(sigma['inward_m']) ** 2
    left_var = float(sigma['lateral_m']) ** 2
    yaw_var = math.radians(float(sigma['yaw_deg'])) ** 2

    fx, fy = arena.forward_vector

    covariance = [0.0] * 36

    covariance[0] = fx * fx * forward_var + fy * fy * left_var
    covariance[1] = fx * fy * (forward_var - left_var)
    covariance[6] = covariance[1]
    covariance[7] = fy * fy * forward_var + fx * fx * left_var

    # Height, roll and pitch cannot be estimated from this 2D scan matcher
    covariance[14] = 1e6
    covariance[21] = 1e6
    covariance[28] = 1e6

    covariance[35] = yaw_var

    return covariance


class LocalisationNode(Node):

    # Initialise the arena, sensor mounting, prior and ROS interfaces
    def __init__(self):
        super().__init__('localisation_node')

        self.arena = load_arena_frame()
        self.sensors = load_sensor_config()
        self.config = load_localisation_config()
        self.match = load_match_config()

        # The prior comes from match.yaml only, never from simulator truth
        self.setup = tracking_setup(self.arena, self.sensors, self.config, self.match)
        self.walls = self.setup.walls
        self.initial_pose = self.setup.initial_pose
        self.initial_seeds = list(self.setup.initial_seeds)

        lidar = self.sensors['lidar']
        self.lidar_frame = lidar['frame_id']

        self.footprint = tuple(
            float(v)
            for v in self.sensors['robot']['footprint_m']
        )

        self.home_target = match_pose(
            self.arena, self.footprint[0], self.match, 'end'
        )

        self.state = TrackState()
        self.last_validity = None

        # These are provisional covariance values, not a fitted posterior
        self.covariance = pose_covariance(
            self.arena,
            self.config,
        )

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/localisation/pose',
            10,
        )

        self.valid_pub = self.create_publisher(
            Bool,
            '/localisation/valid',
            10,
        )

        # Per-scan evidence, stamped with the scan, for benchmarking and debugging
        self.diagnostics_pub = self.create_publisher(
            DiagnosticArray,
            '/localisation/diagnostics',
            10,
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            lidar['topic'],
            self.on_scan,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            'LiDAR-only localisation ready: '
            f'map={self.arena.frame_id}, '
            f'scan={lidar["topic"]}, '
            f'initial_pose={self.initial_pose}'
        )

    # Report localisation validity and log only when its state changes
    def publish_validity(self, valid, reason=''):
        message = Bool()
        message.data = bool(valid)
        self.valid_pub.publish(message)

        if valid == self.last_validity:
            return

        self.last_validity = valid

        if valid:
            self.get_logger().info('Localisation valid')
        else:
            self.get_logger().warning(
                f'Localisation invalid: {reason}'
            )

    # Process each LiDAR scan and estimate the robot's map pose
    def on_scan(self, scan):
        received = self.get_clock().now()
        started = time.perf_counter()
        initialising = self.previous_pose is None

        if scan.header.frame_id.lstrip('/') != self.lidar_frame:
            reason = f'unexpected scan frame {scan.header.frame_id}'
            self.publish_validity(False, reason)
            self.publish_diagnostics(scan.header.stamp, received, started,
                                     initialising, reason)
            return

        try:
            # Matched from the home-wall prior until the first acceptance, then checked
            # against the walls and the last accepted pose; only an accepted pose is kept
            stamp_s = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
            was_lost = self.state.lost
            result, point_count, assessment, self.state = track_scan(
                self.setup,
                self.state,
                stamp_s,
                scan.ranges,
                scan.angle_min,
                scan.angle_increment,
                scan.range_min,
                scan.range_max,
            )

        except (ValueError, TypeError, ArithmeticError) as error:
            self.publish_validity(False, str(error))
            self.publish_diagnostics(scan.header.stamp, received, started,
                                     initialising, str(error))
            return

        self.publish_diagnostics(scan.header.stamp, received, started,
                                 initialising, assessment.reason, result, point_count,
                                 assessment)

        if self.state.lost and not was_lost:
            self.get_logger().error(
                'Localisation lost: too long since the last accepted pose to rule out a '
                'rotated pose; staying invalid')

        if not assessment.valid:
            self.publish_validity(False, assessment.reason)
            return

        self.publish_pose(
            result.pose,
            scan.header.stamp,
        )

        self.publish_validity(True)

    # The last accepted pose, never a rejected candidate
    @property
    def previous_pose(self):
        return self.state.pose

    # Publish the scan's outcome, valid or not, stamped with the scan it came from
    def publish_diagnostics(self, stamp, received, started, initialising, reason,
                            result=None, point_count=0, assessment=None):
        processing_ms = (time.perf_counter() - started) * 1e3
        scan_age_ms = (received - Time.from_msg(stamp)).nanoseconds * 1e-6

        status = DiagnosticStatus()
        status.name = 'localisation'
        status.hardware_id = self.lidar_frame
        status.message = reason
        values = {
            'processing_ms': f'{processing_ms:.3f}',
            'scan_age_ms': f'{scan_age_ms:.3f}',
            'initialising': str(initialising),
            'point_count': str(point_count),
        }

        if result is None:
            status.level = DiagnosticStatus.ERROR
            values['valid'] = 'False'
        else:
            valid = assessment.valid if assessment else result.valid
            status.level = DiagnosticStatus.OK if valid else DiagnosticStatus.WARN
            x, y, yaw = result.pose
            values.update({
                'valid': str(valid),
                'matcher_valid': str(result.valid),
                'candidate_x_m': f'{x:.6f}',
                'candidate_y_m': f'{y:.6f}',
                'candidate_yaw_deg': f'{math.degrees(yaw):.4f}',
                'rms_error_m': f'{result.rms_error_m:.6f}',
                'inlier_count': str(result.inlier_count),
                'iterations': str(result.iterations),
            })
            for wall, count in result.wall_inliers.items():
                values[f'inliers_{wall}'] = str(count)
            if assessment:
                for check, ok in assessment.passed.items():
                    values[f'check_{check}'] = str(ok)
                # Approximate sigmas assume range_sigma_m; they are not a calibrated posterior
                for key, value in assessment.details.items():
                    values[key] = f'{value:.6g}' if isinstance(value, float) else str(value)

        status.values = [KeyValue(key=k, value=v) for k, v in values.items()]

        message = DiagnosticArray()
        message.header.stamp = stamp
        message.header.frame_id = self.arena.frame_id
        message.status = [status]
        self.diagnostics_pub.publish(message)

    # Publish the estimated x, y and yaw in the fixed map frame
    def publish_pose(self, pose, stamp):
        x, y, yaw = pose

        message = PoseWithCovarianceStamped()

        message.header.stamp = stamp
        message.header.frame_id = self.arena.frame_id

        message.pose.pose.position.x = float(x)
        message.pose.pose.position.y = float(y)
        message.pose.pose.position.z = 0.0

        message.pose.pose.orientation.x = 0.0
        message.pose.pose.orientation.y = 0.0
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)

        message.pose.covariance = self.covariance

        self.pose_pub.publish(message)


# Start the localisation ROS node
def main(args=None):
    rclpy.init(args=args)
    node = LocalisationNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
