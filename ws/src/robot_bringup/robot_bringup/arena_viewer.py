#!/usr/bin/env python3
"""arena_viewer -- watch arena_localizer's idea of where the robot is, live.

Draws the arena from above with our wall at the bottom, the robot where the
localizer thinks it is, its trail, the particle cloud, and every lidar point
placed using that estimate. That last part is the accuracy check: when the
estimate is right, the dots sit on the drawn walls. When it is off, the walls
in the dots come out shifted or rotated against the drawn ones.

It also draws where the wheels alone would put the robot, so you can see how
much the lidar is correcting.

    ros2 run robot_control arena_localizer     # needs this running
    ros2 run robot_bringup arena_viewer

and Ctrl-click the address it prints. Works the same next to the sim or the
real robot. It only listens, so it is safe to run next to a driving node.

Not for matches: the rules forbid any remote connection during one (R8).
"""
import json
import math
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, PolygonStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from robot_bringup.lidar_viewer import _tailscale_name

WEB_DIR = os.path.join(os.path.dirname(__file__), 'web')


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _compose(a, b):
    """Pose b expressed through transform a, both as (x, y, th)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    th = a[2] + b[2]
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.atan2(math.sin(th), math.cos(th)))


def _inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def _add(trail, x, y, step=0.02, limit=5000):
    """Append to a trail if we have moved at least step metres."""
    if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) >= step:
        trail.append([round(x, 3), round(y, 3)])
        if len(trail) > limit:
            del trail[0]


class ArenaViewer(Node):

    def __init__(self):
        super().__init__('arena_viewer')

        self.declare_parameter('port', 8082)
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('url_host', '')   # name to print; empty = ask Tailscale

        self._cond = threading.Condition()
        self._blob = None        # latest state, already JSON-encoded
        self._seq = 0            # bumped on every pose, so streams send each once
        self.arena = None
        self.particles = []
        self.scan = None
        self.odom = None          # latest odometry pose, (x, y, th)
        # Kept here, not in the page, so a page opened mid-run still sees the
        # whole history and how far the wheels have drifted since the start.
        self.trail = []           # estimated path
        self.odom_trail = []      # where the wheels alone say we went
        self.anchor = None        # lines odometry up with the arena at the start
        self.trails_id = 0        # bumped on every clear, so pages clear too

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PolygonStamped, 'arena', self.on_arena, latched)
        self.create_subscription(PoseArray, 'arena_particles', self.on_particles, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'arena_pose', self.on_pose, 10)

        port = self.get_parameter('port').value
        host = self.get_parameter('host').value
        self._httpd = ThreadingHTTPServer((host, port), _make_handler(self))
        self._httpd.daemon_threads = True    # open browser tabs must not block exit
        threading.Thread(target=self._httpd.serve_forever, daemon=True).start()

        name = self.get_parameter('url_host').value or _tailscale_name()
        lines = ['showing /arena_pose. Ctrl-click to open:']
        if name:
            lines.append(f'    http://{name}:{port}    <- any laptop on Tailscale')
        lines.append(f'    http://localhost:{port}    <- this machine only')
        self.get_logger().info('\n'.join(lines))

    # ------------------------------------------------------------------ input

    def on_arena(self, msg: PolygonStamped):
        self.arena = [[p.x, p.y] for p in msg.polygon.points]

    def on_particles(self, msg: PoseArray):
        self.particles = [[round(p.position.x, 3), round(p.position.y, 3),
                           round(_yaw(p.orientation), 2)] for p in msg.poses]

    def on_scan(self, msg: LaserScan):
        self.scan = {
            'angle_min': msg.angle_min,
            'angle_increment': msg.angle_increment,
            'range_min': msg.range_min,
            'range_max': msg.range_max,
            # Millimetres as integers, as in lidar_viewer; 0 = no return.
            'ranges_mm': [round(r * 1000) if math.isfinite(r) else 0 for r in msg.ranges],
        }

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, _yaw(p.orientation))

    def clear_trails(self):
        with self._cond:
            self.trail, self.odom_trail = [], []
            self.anchor = None
            self.trails_id += 1

    def on_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        c = msg.pose.covariance
        pose = (p.position.x, p.position.y, _yaw(p.orientation))

        # The localizer restarted, so it jumped back to the start: new trails.
        if self.trail and math.hypot(pose[0] - self.trail[-1][0],
                                     pose[1] - self.trail[-1][1]) > 0.5:
            self.clear_trails()

        wheels = None
        with self._cond:
            _add(self.trail, pose[0], pose[1])
            if self.odom is not None:
                # Line odometry up with the estimate once, then let it drift.
                if self.anchor is None:
                    self.anchor = _compose(pose, _inverse(self.odom))
                wheels = _compose(self.anchor, self.odom)
                _add(self.odom_trail, wheels[0], wheels[1])

        blob = json.dumps({
            'arena': self.arena,
            'pose': {
                'x': pose[0], 'y': pose[1], 'th': pose[2],
                'sd_x': math.sqrt(max(c[0], 0.0)), 'sd_y': math.sqrt(max(c[7], 0.0)),
                'sd_th': math.sqrt(max(c[35], 0.0)),
            },
            'particles': self.particles,
            'scan': self.scan,
            'wheels': None if wheels is None else
                      {'x': wheels[0], 'y': wheels[1], 'th': wheels[2]},
            'trails_id': self.trails_id,
        })
        with self._cond:
            self._blob = blob
            self._seq += 1
            self._cond.notify_all()

    def history(self):
        """Both trails so far, JSON-encoded, for a page that has just opened."""
        with self._cond:
            return json.dumps({'trail': self.trail, 'odom_trail': self.odom_trail,
                               'trails_id': self.trails_id})

    def wait_for_pose(self, last_seq, timeout):
        """Block until a pose newer than last_seq arrives. Returns (seq, blob)."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != last_seq, timeout=timeout)
            return self._seq, self._blob

    def stop(self):
        self._httpd.shutdown()


def _make_handler(viewer):

    class Handler(BaseHTTPRequestHandler):

        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass                          # keep the ROS console readable

        def _send(self, code, body, content_type):
            payload = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def do_GET(self):
            path = self.path.split('?', 1)[0]
            if path in ('/', '/index.html'):
                try:
                    with open(os.path.join(WEB_DIR, 'arena.html'), 'rb') as f:
                        self._send(200, f.read(), 'text/html; charset=utf-8')
                except FileNotFoundError:
                    self._send(404, 'arena.html missing', 'text/plain')
            elif path == '/stream':
                self._stream()
            else:
                self._send(404, 'not found', 'text/plain')

        def do_POST(self):
            if self.path == '/clear':
                viewer.clear_trails()
                self._send(200, '{"ok":true}', 'application/json')
            else:
                self._send(404, 'not found', 'text/plain')

        def _stream(self):
            """Server-Sent Events: one message per pose, as each one arrives."""
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            seq = -1
            try:
                # The history first, then one message per pose.
                self.wfile.write(f'event: history\ndata: {viewer.history()}\n\n'.encode())
                while True:
                    new_seq, blob = viewer.wait_for_pose(seq, timeout=1.0)
                    if new_seq == seq or blob is None:
                        self.wfile.write(b': waiting\n\n')   # lets the page say "no data"
                    else:
                        seq = new_seq
                        self.wfile.write(f'data: {blob}\n\n'.encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass                      # browser tab closed

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = ArenaViewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C arrives as ExternalShutdownException; see CLAUDE.md.
        pass
    except Exception:
        # Ctrl-C can also land while spin() is setting up its next wait, and then
        # rclpy raises RCLError ("context is not valid") instead. Still a clean
        # shutdown. Any error while ROS is still up is a real bug: let it through.
        if rclpy.ok():
            raise
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
