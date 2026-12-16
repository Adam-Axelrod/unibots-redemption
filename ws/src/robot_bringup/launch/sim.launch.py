"""Launch the simulated robot. Nothing here touches hardware.

    ros2 launch robot_bringup sim.launch.py
    ros2 launch robot_bringup sim.launch.py world:=furnished_room
    ros2 launch robot_bringup sim.launch.py drive:=diff    # wheels that cannot strafe
    ros2 launch robot_bringup sim.launch.py world:=competition_arena \
        start_x_m:=0.20 start_y_m:=-1.15 start_yaw_deg:=90  # move ground truth only
    ros2 launch robot_bringup sim.launch.py world:=competition_arena \
        lidar_profile:=ms200 lidar_seed:=1     # noisy MS200-like scans at 12.5 Hz
    ros2 launch robot_bringup sim.launch.py world:=competition_arena \
        opponent_count:=3 opponent_seed:=1     # three robots driving at random

Then open http://localhost:8080 and, in another terminal, run whatever you are
working on:  ros2 run robot_control square_driver
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from robot_bringup.lidar_tf import lidar_transform


LIDAR_PROFILES = ('ideal', 'ms200')


# The ideal profile is sim_node's own defaults; any other is a parameter file.
def lidar_profile_parameters(profile):
    if profile not in LIDAR_PROFILES:
        raise ValueError(f"lidar_profile must be one of {', '.join(LIDAR_PROFILES)}, "
                         f'got {profile!r}')
    if profile == 'ideal':
        return []
    share = Path(get_package_share_directory('robot_sim'))
    return [str(share / 'config' / f'{profile}.yaml')]


def _sim_node(context):
    world = LaunchConfiguration('world')
    port = LaunchConfiguration('viz_port')
    drive = LaunchConfiguration('drive')
    seed = ParameterValue(LaunchConfiguration('lidar_seed'), value_type=int)
    opponents = {
        'opponent_count': ParameterValue(LaunchConfiguration('opponent_count'), value_type=int),
        'opponent_seed': ParameterValue(LaunchConfiguration('opponent_seed'), value_type=int),
        'opponent_max_speed_m_s': ParameterValue(
            LaunchConfiguration('opponent_max_speed_m_s'), value_type=float),
        'opponent_max_turn_deg_s': ParameterValue(
            LaunchConfiguration('opponent_max_turn_deg_s'), value_type=float),
    }
    # Kept as strings so an omitted value stays '' rather than a number.
    start = {name: ParameterValue(LaunchConfiguration(name), value_type=str)
             for name in ('start_x_m', 'start_y_m', 'start_yaw_deg')}
    profile = lidar_profile_parameters(
        LaunchConfiguration('lidar_profile').perform(context))

    return [Node(
        package='robot_sim',
        executable='sim_node',
        name='sim_node',
        output='screen',
        parameters=[*profile, {'world': world, 'viz_port': port, 'drive': drive,
                               'lidar_seed': seed, **start, **opponents}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='empty_room',
            description='empty_room | furnished_room | l_shaped_room '
                        '(add your own in robot_sim/world.py)'),
        DeclareLaunchArgument(
            'viz_port', default_value='8080',
            description='port for the browser visualiser'),
        DeclareLaunchArgument(
            'drive', default_value='mecanum',
            description="mecanum | diff -- diff ignores linear.y, like wheels "
                        'that cannot strafe'),
        DeclareLaunchArgument(
            'start_x_m', default_value='',
            description='simulator start x, map frame, metres; give all three '
                        'start_* or none (none = the world\'s own start)'),
        DeclareLaunchArgument(
            'start_y_m', default_value='',
            description='simulator start y, map frame, metres'),
        DeclareLaunchArgument(
            'start_yaw_deg', default_value='',
            description='simulator start heading, map frame, degrees'),
        DeclareLaunchArgument(
            'lidar_profile', default_value='ideal',
            description='ideal | ms200 -- ms200 adds provisional noise and '
                        'dropout, 360 beams at 12.5 Hz, 0 for no return'),
        DeclareLaunchArgument(
            'lidar_seed', default_value='0',
            description='seed for the simulated LiDAR noise and dropout'),
        DeclareLaunchArgument(
            'opponent_count', default_value='0',
            description='0 to 3 opponents at the other walls (competition_arena only)'),
        DeclareLaunchArgument(
            'opponent_seed', default_value='0',
            description='seed for the opponents\' start offsets and motion'),
        DeclareLaunchArgument(
            'opponent_max_speed_m_s', default_value='0.5',
            description='opponent speed limit; 0 with a 0 turn rate keeps them still'),
        DeclareLaunchArgument(
            'opponent_max_turn_deg_s', default_value='180.0',
            description='opponent turn-rate limit, degrees per second'),

        OpaqueFunction(function=_sim_node),

        # The sim publishes odom -> base_footprint itself. These two fill in the
        # rest of the tree so /scan can be transformed like it is on the robot.
        # The lidar mounting is shared with the real robot via sensors.yaml.
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_footprint_to_base_link',
            arguments=['0', '0', '0.05', '0', '0', '0',
                       'base_footprint', 'base_link'],
        ),
        lidar_transform(),
    ])
