"""Replay a recorded run from the real robot, on a laptop.

Runs are recorded on the robot by run_recorder and copied to the laptop's
ws/bags/ by scripts/sync_runs.sh. In the sim container (docker compose exec
sim bash), play one back and watch it in the arena viewer, http://localhost:8082:

    ros2 launch robot_bringup replay.launch.py run:=run_20261210_143012

Exactly as it happened: every topic, including the robot's own /arena_pose.

    ros2 launch robot_bringup replay.launch.py run:=run_20261210_143012 relocalize:=true

Plays only what the hardware measured (/scan, /odom, /imu, ...) and runs a
fresh arena_localizer on it, with the parameters the run used. Use this to
try a change to the localizer on real data: edit, rebuild, replay, compare.

Stop the simulator first (or start the sim container without it), or its own
/scan and /odom will mix with the recording's. `ls /ws/bags` lists the runs.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BAGS = '/ws/bags'

# What the hardware itself measured or was told. Everything else in a bag was
# worked out from these on the robot, and is what a relocalize run recomputes.
RAW_TOPICS = ['/scan', '/odom', '/odom_raw', '/imu', '/battery', '/cmd_vel',
              '/tf_static', '/rosout']


def launch_setup(context):
    run = LaunchConfiguration('run').perform(context)
    relocalize = LaunchConfiguration('relocalize').perform(context).lower() == 'true'
    rate = LaunchConfiguration('rate').perform(context)

    run_dir = run if os.path.isabs(run) else os.path.join(BAGS, run)
    bag = os.path.join(run_dir, 'bag')
    if not os.path.isdir(bag):
        raise RuntimeError(f'no recording at {bag}. Runs here: '
                           + ', '.join(sorted(os.listdir(BAGS))) if os.path.isdir(BAGS)
                           else f'no recording at {bag}, and no {BAGS} folder')

    play = ['ros2', 'bag', 'play', bag, '--rate', rate]
    actions = []
    if relocalize:
        play += ['--topics'] + RAW_TOPICS
        params = os.path.join(run_dir, 'params', 'arena_localizer.yaml')
        actions.append(Node(
            package='robot_control', executable='arena_localizer',
            name='arena_localizer', output='screen',
            # The run's own settings (arena_size above all), if it saved them.
            parameters=[params] if os.path.isfile(params) else [],
        ))
    actions.append(Node(package='robot_bringup', executable='arena_viewer',
                        name='arena_viewer', output='screen'))
    actions.append(ExecuteProcess(cmd=play, output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('run', description='run folder in ws/bags, e.g. run_20261210_143012'),
        DeclareLaunchArgument('relocalize', default_value='false',
                              description='replay only the raw sensor data, and run '
                                          'a fresh arena_localizer on it'),
        DeclareLaunchArgument('rate', default_value='1.0',
                              description='playback speed: 2.0 is twice as fast'),
        OpaqueFunction(function=launch_setup),
    ])
