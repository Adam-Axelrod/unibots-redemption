#!/usr/bin/env python3
"""run_recorder -- record every test run on the real robot, without being asked.

A run starts when something starts publishing /cmd_vel (sweep_planner,
arena_sweep, teleop, a `ros2 topic pub`...) and ends a few seconds after the
last publisher goes away. For each run it saves, under ws/bags/run_<time>/:

    bag/          every topic, via ros2 bag record -a. Includes /rosout, so
                  every node's log messages are in there too
    params/       each running node's parameters (ros2 param dump), so a
                  replay can use the same settings
    run.json      when it started and ended, and which nodes were running
    .recording    present only while recording. The laptop's sync script
                  (scripts/sync_runs.sh) skips runs that still have it

robot.launch.py starts this, so every run is recorded with no extra step.
Turn it off with: docker compose ... robot.launch.py record:=false

Replay a run on a laptop: see scripts/sync_runs.sh and replay.launch.py.
"""
import datetime
import json
import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class RunRecorder(Node):

    def __init__(self):
        super().__init__('run_recorder')

        self.declare_parameter('output_dir', '/ws/bags')
        self.declare_parameter('trigger_topic', '/cmd_vel')
        self.declare_parameter('stop_after', 3.0)    # s with no publisher before stopping

        self.output_dir = self.get_parameter('output_dir').value
        self.trigger = self.get_parameter('trigger_topic').value
        self.stop_after = self.get_parameter('stop_after').value

        self.proc = None          # the ros2 bag record process
        self.run_dir = None
        self.info = None
        self.quiet_since = None

        self.create_timer(0.5, self.check)
        self.get_logger().info(
            f'recording every run to {self.output_dir}: a run starts when '
            f'something publishes {self.trigger}')

    def check(self):
        drivers = self.count_publishers(self.trigger)
        if drivers and self.proc is None:
            self.start()
        elif not drivers and self.proc is not None:
            now = time.monotonic()
            if self.quiet_since is None:
                self.quiet_since = now
            elif now - self.quiet_since >= self.stop_after:
                self.stop()
        if drivers:
            self.quiet_since = None

    # ---------------------------------------------------------------- a run

    def start(self):
        stamp = datetime.datetime.now()
        name = 'run_' + stamp.strftime('%Y%m%d_%H%M%S')
        self.run_dir = os.path.join(self.output_dir, name)
        os.makedirs(os.path.join(self.run_dir, 'params'), exist_ok=True)
        open(os.path.join(self.run_dir, '.recording'), 'w').close()

        # Its own process group, so Ctrl-C in the launch terminal reaches us
        # first and we can stop it cleanly: a killed recorder leaves a bag
        # without its metadata.yaml, which ros2 bag play then refuses.
        log = open(os.path.join(self.run_dir, 'record.log'), 'w')
        self.proc = subprocess.Popen(
            ['ros2', 'bag', 'record', '-a', '-o', os.path.join(self.run_dir, 'bag')],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

        self.info = {'name': name, 'started': stamp.isoformat(timespec='seconds')}
        self.write_info()
        self.get_logger().info(f'run started: {name}')
        # The node that triggered this may still be starting up: look in a moment.
        threading.Thread(target=self.snapshot, args=(self.run_dir,), daemon=True).start()

    def snapshot(self, run_dir):
        """Save which nodes are running, and their parameters."""
        time.sleep(2.0)
        try:
            out = subprocess.run(['ros2', 'node', 'list'], capture_output=True,
                                 text=True, timeout=10).stdout
        except subprocess.TimeoutExpired:
            return
        nodes = [n for n in out.split() if n.startswith('/')]
        for node in nodes:
            if node in ('/run_recorder', '/rosbag2_recorder') or node.startswith('/_'):
                continue
            try:
                dump = subprocess.run(['ros2', 'param', 'dump', node], capture_output=True,
                                      text=True, timeout=10).stdout
            except subprocess.TimeoutExpired:
                continue
            if dump:
                fname = node.strip('/').replace('/', '__') + '.yaml'
                with open(os.path.join(run_dir, 'params', fname), 'w') as f:
                    f.write(dump)
        if self.run_dir == run_dir and self.info is not None:
            self.info['nodes'] = nodes
            self.write_info()

    def stop(self):
        if self.proc is None:
            return
        os.killpg(self.proc.pid, signal.SIGINT)      # lets it write metadata.yaml
        try:
            self.proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            self.get_logger().warn('ros2 bag record did not stop; killing it')
            os.killpg(self.proc.pid, signal.SIGKILL)
        self.proc = None

        ended = datetime.datetime.now()
        started = datetime.datetime.fromisoformat(self.info['started'])
        self.info['ended'] = ended.isoformat(timespec='seconds')
        self.info['seconds'] = round((ended - started).total_seconds())
        self.write_info()
        try:
            os.remove(os.path.join(self.run_dir, '.recording'))
        except FileNotFoundError:
            pass
        self.get_logger().info(f'run saved: {self.info["name"]} ({self.info["seconds"]} s)')
        self.run_dir = self.info = None

    def write_info(self):
        with open(os.path.join(self.run_dir, 'run.json'), 'w') as f:
            json.dump(self.info, f, indent=2)


def main(args=None):
    rclpy.init(args=args)
    node = RunRecorder()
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
        node.stop()            # finish the bag properly if a run is in progress
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
