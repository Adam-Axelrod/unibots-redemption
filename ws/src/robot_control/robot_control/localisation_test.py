#!/usr/bin/env python3
"""localisation_test -- drive a waypoint circuit on LiDAR localisation alone, and log it.

Read-only by default: it watches /localisation/pose, /localisation/valid and
/scan, shows them at http://<host>:8082 and logs CSV, but never creates a
/cmd_vel publisher. Push the robot round the route by hand and watch the
estimated error to each waypoint.

    ros2 run robot_control localisation_test                           # dry run
    ros2 run robot_control localisation_test --ros-args -p stop_after:=start
    ros2 run robot_control localisation_test --ros-args \\
        -p enable_motion:=true -p stop_after:=staging                  # drives

Routes (route:=circuit | turn_test, cut short with stop_after:=<waypoint>):

    circuit    start, staging, corner1..corner4, return_staging, home_stop
    turn_test  start, staging, turn 90 deg left at staging, turn back

It drives turn-then-drive: it turns on the spot, then drives straight forward,
never both. Any fault while active -- invalid or stale localisation, a stale
scan, a pose jump, an obstacle or unseen gap in the path, no progress, a time
limit, another /cmd_vel publisher -- stops it for good: restart to try again.
See waypoint_control.py. It never subscribes to /odom.

The safe home stop is 0.10 m inward of match.yaml's end pose, reached facing
the home wall. Reaching it is not reaching the full end pose; the summary says
which.

Logs: <log_dir>/<run id>/run.yaml, ticks.csv, waypoints.csv, summary.yaml.
"""
import csv
import math
import time
from dataclasses import asdict, fields
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from localisation.frames import get_config_path, load_arena_frame, load_match_config
from localisation.sensors import lidar_mount, load_sensor_config
from robot_control.driver_view import DriverView
from robot_control.util import angle_diff, yaw_from_quaternion
from robot_control.waypoint_control import (
    ACTIVE, DONE, Context, Inputs, Params, State, scan_view, step, summary)
from robot_control.waypoints import build_route, check_route, home_pose

TICK_FIELDS = ['t_s', 'phase', 'wp_index', 'wp_name', 'target_x', 'target_y',
               'est_x', 'est_y', 'est_yaw_deg', 'pose_stamp', 'pose_age_s', 'valid',
               'valid_age_s', 'scan_age_s', 'cmd_vx', 'cmd_vy', 'cmd_wz',
               'intended_vx', 'intended_wz', 'err_pos_m', 'err_yaw_deg', 'warning', 'event']
WAYPOINT_FIELDS = ['run_id', 'wp_index', 'wp_name', 'target_x', 'target_y', 'target_yaw_deg',
                   'outcome', 'reason', 't_arrive_s', 'est_x', 'est_y', 'est_yaw_deg',
                   'est_err_m', 'est_err_yaw_deg', 'est_spread_m', 'pose_stamp',
                   'true_x', 'true_y', 'true_yaw_deg', 'true_err_m', 'true_err_yaw_deg',
                   'loc_err_m', 'loc_err_yaw_deg', 'truth_source', 'notes']


def _r(value, digits=4):
    return '' if value is None else round(value, digits)


# The arena walls as occupied cells, which driver_view draws as its map
def wall_grid(arena, res=0.02):
    cells = set()
    for (x0, y0), (x1, y1) in arena.wall_segments().values():
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / (res / 2.0)))
        for k in range(n + 1):
            x, y = x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n
            cells.add((math.floor(x / res), math.floor(y / res)))
    return {'res': res, 'occupied': sorted(cells), 'blocked': [], 'free': []}


class LocalisationTest(Node):

    def __init__(self):
        super().__init__('localisation_test')
        sensors = load_sensor_config()

        self.declare_parameter('enable_motion', False)
        self.declare_parameter('route', 'circuit')
        self.declare_parameter('stop_after', '')
        self.declare_parameter('inset_m', 0.30)
        self.declare_parameter('home_stop_inset_m', 0.10)
        self.declare_parameter('home_approach_m', 0.30)
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('view_port', 8082)            # 0 turns the view off
        self.declare_parameter('log_dir', 'log/localisation_test')
        self.declare_parameter('run_label', '')               # e.g. the git revision
        self.declare_parameter('run_id', '')                  # default: time and label
        defaults = Params(protect_sector_deg=tuple(sensors['lidar']['usable_sector_deg']))
        for f in fields(Params):
            value = getattr(defaults, f.name)
            self.declare_parameter(f.name, list(value) if isinstance(value, tuple) else value)
        value = self.get_parameter
        params = Params(**{f.name: value(f.name).value for f in fields(Params)})

        self.motion = bool(value('enable_motion').value)
        self.arena = load_arena_frame()
        self.match = load_match_config()
        self.footprint = tuple(float(v) for v in sensors['robot']['footprint_m'])
        (mx, my, _), (_, _, myaw) = lidar_mount(sensors)
        self.mount = ((mx, my), myaw)
        self.scan_topic = sensors['lidar']['topic']
        route = build_route(self.arena, self.footprint, self.match,
                            route=value('route').value,
                            inset_m=value('inset_m').value,
                            home_stop_inset_m=value('home_stop_inset_m').value,
                            home_approach_m=value('home_approach_m').value,
                            stop_after=value('stop_after').value)
        self.ctx = Context(route, self.arena, self.footprint, params, self.motion,
                           home_pose(self.arena, self.footprint, self.match))
        self.state = State()
        self.inp = Inputs(now=time.monotonic())
        self.valid_counts = [0, 0]
        self.max_cmd = [0.0, 0.0]
        self.trail = []
        self.events = []

        # The route is checked before anything moves
        self.route_report = check_route(route, self.arena, self.footprint,
                                        params.min_clearance_m, math.radians(params.realign_deg))
        bad = [f'{leg.kind} to {leg.waypoint}: {why}' for leg, _, ok, why in self.route_report if not ok]
        if bad:
            message = 'route check failed: ' + '; '.join(bad)
            self.get_logger().error(message)
            if self.motion:
                self.state.phase, self.state.reason = 'ABORTED', message

        # Logs
        label = value('run_label').value
        self.run_id = value('run_id').value or (
            time.strftime('%Y%m%d-%H%M%S') + (f'-{label}' if label else ''))
        self.log_dir = Path(value('log_dir').value).expanduser().resolve() / self.run_id
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self._write_run_yaml(label)
        self.tick_file = (self.log_dir / 'ticks.csv').open('w', newline='')
        self.ticks = csv.DictWriter(self.tick_file, TICK_FIELDS)
        self.ticks.writeheader()
        self.last_flush = 0.0
        self.finished = False

        # ROS interfaces: /cmd_vel exists only when motion is enabled
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10) if self.motion else None
        self.create_subscription(PoseWithCovarianceStamped, '/localisation/pose', self.on_pose, 10)
        self.create_subscription(Bool, '/localisation/valid', self.on_valid, 10)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_timer(1.0 / float(value('rate').value), self.tick)

        self.viewer = None
        port = value('view_port').value
        if port:
            try:
                self.viewer = DriverView(port)
                self.viewer.start()
                self.viewer.set_map(wall_grid(self.arena))
                self.create_timer(0.2, self.update_view)
                self.create_timer(5.0, lambda: self.viewer.set_map(wall_grid(self.arena)))
            except OSError as err:
                self.viewer = None
                self.get_logger().warn(f'no live view: cannot use port {port} ({err})')

        mode = 'MOTION ENABLED' if self.motion else 'dry run: never publishes /cmd_vel'
        self.get_logger().info(
            f'{mode}; route {[w.name for w in route]}; logging to {self.log_dir}'
            + (f'; view on port {port}' if self.viewer else ''))

    # ------------------------------------------------------------------ input

    def on_pose(self, msg):
        p = msg.pose.pose
        self.inp.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        self.inp.pose_rx = time.monotonic()
        self.inp.pose_seq += 1
        self.inp.pose_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_valid(self, msg):
        self.inp.valid = bool(msg.data)
        self.inp.valid_rx = time.monotonic()
        self.valid_counts[0 if msg.data else 1] += 1
        if not msg.data:
            self.inp.invalid_count += 1
            if self.motion and self.state.phase in ACTIVE:
                self.tick()                       # stop now, not at the next tick

    def on_scan(self, msg):
        (mx, my), myaw = self.mount
        self.inp.scan = scan_view(msg.ranges, msg.angle_min, msg.angle_increment,
                                  msg.range_min, msg.range_max, (mx, my), myaw)
        self.inp.scan_rx = time.monotonic()

    # ---------------------------------------------------------- control loop

    def tick(self):
        now = time.monotonic()
        self.inp.now = now
        if self.pub is not None:
            self.inp.other_cmd_publishers = max(0, self.count_publishers('/cmd_vel') - 1)
        else:
            self.inp.other_cmd_publishers = self.count_publishers('/cmd_vel')

        cmd, events = step(self.state, self.inp, self.ctx)
        if self.pub is not None:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = (float(v) for v in cmd)
            self.pub.publish(msg)
        self.max_cmd[0] = max(self.max_cmd[0], math.hypot(cmd[0], cmd[1]))
        self.max_cmd[1] = max(self.max_cmd[1], abs(cmd[2]))

        for kind, detail in events:
            self.events.append((round(now, 3), kind, detail))
            # rclpy forbids one call site logging at two severities
            if kind == 'aborted':
                self.get_logger().error(f'aborted: {detail}')
            else:
                self.get_logger().info(f'{kind} {detail}'.strip())
            if kind in ('settled', 'aborted', 'complete'):
                self._write_waypoints()
        self._log_tick(now, cmd, events)
        if self.inp.pose is not None:
            x, y, _ = self.inp.pose
            if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.02:
                self.trail = (self.trail + [(round(x, 3), round(y, 3))])[-2000:]
        if self.state.phase in DONE and not self.finished:
            self.finish()

    # --------------------------------------------------------------- logging

    def _ages(self, now):
        return tuple(None if t is None else now - t
                     for t in (self.inp.pose_rx, self.inp.valid_rx, self.inp.scan_rx))

    def _target(self):
        route = self.ctx.route
        return route[min(self.state.index, len(route) - 1)]

    def _errors(self):
        if self.inp.pose is None:
            return None, None
        w = self._target()
        x, y, yaw = self.inp.pose
        yaw_err = None if w.yaw is None else math.degrees(angle_diff(w.yaw, yaw))
        return math.hypot(w.x - x, w.y - y), yaw_err

    def _log_tick(self, now, cmd, events):
        pose_age, valid_age, scan_age = self._ages(now)
        w = self._target()
        err, yaw_err = self._errors()
        x, y, yaw = self.inp.pose or (None, None, None)
        self.ticks.writerow({
            't_s': round(now - self.state.started, 3) if self.state.started else '',
            'phase': self.state.phase, 'wp_index': self.state.index, 'wp_name': w.name,
            'target_x': _r(w.x), 'target_y': _r(w.y),
            'est_x': _r(x), 'est_y': _r(y),
            'est_yaw_deg': _r(None if yaw is None else math.degrees(yaw), 2),
            'pose_stamp': _r(self.inp.pose_stamp, 6), 'pose_age_s': _r(pose_age, 3),
            'valid': self.inp.valid, 'valid_age_s': _r(valid_age, 3), 'scan_age_s': _r(scan_age, 3),
            'cmd_vx': _r(cmd[0]), 'cmd_vy': _r(cmd[1]), 'cmd_wz': _r(cmd[2]),
            'intended_vx': _r(self.state.intended[0]), 'intended_wz': _r(self.state.intended[2]),
            'err_pos_m': _r(err), 'err_yaw_deg': _r(yaw_err, 2),
            'warning': self.state.warning or (self.state.reason if self.state.phase == 'WAITING' else ''),
            'event': '; '.join(f'{k} {d}'.strip() for k, d in events),
        })
        if now - self.last_flush > 1.0:
            self.tick_file.flush()
            self.last_flush = now

    def _write_run_yaml(self, label):
        configs = {}
        for name in ('arena.yaml', 'sensors.yaml', 'match.yaml'):
            with get_config_path(name).open(encoding='utf-8') as f:
                configs[name] = yaml.safe_load(f)
        params = asdict(self.ctx.params)
        params['protect_sector_deg'] = list(params['protect_sector_deg'])
        run = {
            'run_id': self.run_id, 'run_label': label,
            'date': time.strftime('%Y-%m-%d %H:%M:%S'),
            'enable_motion': self.motion, 'strategy': 'turn_drive',
            'route': [{'name': w.name, 'x': round(w.x, 4), 'y': round(w.y, 4),
                       'yaw_deg': None if w.yaw is None else round(math.degrees(w.yaw), 2)}
                      for w in self.ctx.route],
            'route_check': [{'leg': f'{leg.kind} to {leg.waypoint}', 'clearance_m': round(c, 4),
                             'ok': ok, 'reason': why} for leg, c, ok, why in self.route_report],
            'params': params, 'config': configs,
        }
        with (self.log_dir / 'run.yaml').open('w', encoding='utf-8') as f:
            yaml.safe_dump(run, f, sort_keys=False)

    def _write_waypoints(self):
        results = {r['index']: r for r in self.state.results}
        rows = []
        for i, w in enumerate(self.ctx.route[1:], start=1):
            r = results.get(i)
            row = {k: '' for k in WAYPOINT_FIELDS}
            row.update(run_id=self.run_id, wp_index=i, wp_name=w.name,
                       target_x=_r(w.x), target_y=_r(w.y),
                       target_yaw_deg=_r(None if w.yaw is None else math.degrees(w.yaw), 2),
                       outcome='not_reached')
            if r:
                row.update(outcome=r['outcome'], reason=r['reason'], t_arrive_s=_r(r['time'], 2),
                           est_spread_m=_r(r['spread_m']), pose_stamp=_r(r['pose_stamp'], 6))
                if r['estimate']:
                    x, y, yaw = r['estimate']
                    row.update(est_x=_r(x), est_y=_r(y), est_yaw_deg=_r(math.degrees(yaw), 2),
                               est_err_m=_r(math.hypot(w.x - x, w.y - y)))
                    if w.yaw is not None:
                        row['est_err_yaw_deg'] = _r(math.degrees(abs(angle_diff(w.yaw, yaw))), 2)
            rows.append(row)
        with (self.log_dir / 'waypoints.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, WAYPOINT_FIELDS)
            writer.writeheader()
            writer.writerows(rows)

    def finish(self, interrupted=False):
        """Write the summary once: on COMPLETE, ABORTED or shutdown."""
        if self.finished:
            return
        self.finished = True
        self._write_waypoints()
        out = summary(self.state, self.ctx)
        started = self.state.started
        out.update({
            'run_id': self.run_id,
            'enable_motion': self.motion,
            'interrupted': interrupted,
            'duration_s': None if started is None else round(time.monotonic() - started, 2),
            'valid_messages': self.valid_counts[0],
            'invalid_messages': self.valid_counts[1],
            'max_commanded_speed_m_s': round(self.max_cmd[0], 4),
            'max_commanded_turn_rad_s': round(self.max_cmd[1], 4),
            'events': [list(e) for e in self.events],
        })
        for key in ('end_pose_offset_m', 'end_pose_heading_offset_deg'):
            if key in out:
                out[key] = round(out[key], 4)
        with (self.log_dir / 'summary.yaml').open('w', encoding='utf-8') as f:
            yaml.safe_dump(out, f, sort_keys=False)
        self.tick_file.flush()
        settled = out['waypoints_settled']
        self.get_logger().info(
            f"{out['phase']}: {settled}/{out['waypoints_planned']} waypoints settled"
            + (f" -- {out['reason']}" if out['reason'] else '')
            + f"; home stop {'reached' if out['home_stop_reached'] else 'not reached'}"
            + f"; full end pose {'reached' if out['end_pose_reached'] else 'NOT reached'}"
            + f'; logs in {self.log_dir}')

    # ------------------------------------------------------------------ view

    def update_view(self):
        s = self.state
        now = time.monotonic()
        pose_age, valid_age, scan_age = self._ages(now)

        def fmt(age):
            return '–' if age is None else f'{age:.2f}s'
        validity = {True: 'valid', False: 'INVALID', None: 'no validity'}[self.inp.valid]
        target = self._target()
        err, yaw_err = self._errors()
        text = f'{s.phase} → {target.name} · {validity}'
        if err is not None:
            text += f' · err {err:.3f} m' + ('' if yaw_err is None else f' / {yaw_err:.1f}°')
        text += f' · pose {fmt(pose_age)} scan {fmt(scan_age)}'
        if not self.motion:
            text += ' · DRY RUN'
        note = s.reason if s.phase in ('WAITING', 'ABORTED') else s.warning
        if note:
            text += f' · {note}'
        if self.inp.pose is None:
            self.viewer.set_state({'waiting': True, 'doing': text, 'alert': True})
            return
        x, y, yaw = self.inp.pose
        sector = self.ctx.params.protect_sector_deg
        self.viewer.set_state({
            'x': x, 'y': y, 'yaw': yaw,
            'vx': s.intended[0], 'vy': s.intended[1], 'wz': s.intended[2],
            'start_yaw': self.ctx.route[0].yaw,
            'doing': text,
            'alert': s.phase == 'ABORTED' or self.inp.valid is not True or bool(s.warning),
            'time': 0.0 if s.started is None else now - s.started,
            'view': math.radians(min(abs(sector[0]), abs(sector[1]))),
            'points': [] if self.inp.scan is None else
            [(round(px, 3), round(py, 3)) for px, py in self.inp.scan.points()],
            'trail': self.trail,
            'goal': (target.x, target.y),
            'aim': None,
            'path': [(w.x, w.y) for w in self.ctx.route],
        })

    def stop(self):
        if self.viewer is not None:
            self.viewer.stop()
        self.tick_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = LocalisationTest()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C arrives as ExternalShutdownException; see CLAUDE.md.
        pass
    except Exception:
        # Ctrl-C can also invalidate the context inside the executor
        if rclpy.ok():
            raise
    finally:
        # After Ctrl-C the context is gone and the 0.5 s firmware watchdog stops
        # the robot; otherwise send the stop ourselves.
        if rclpy.ok() and node.pub is not None:
            node.pub.publish(Twist())
        node.finish(interrupted=node.state.phase not in DONE)
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
