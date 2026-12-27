"""Launch the REAL robot. Run this on the Raspberry Pi, not on your laptop.

Before this will do anything, the micro-ROS agent must be running in another
terminal (see scripts/start_agent.sh) -- that is what puts the ESP32's topics
on the ROS graph, /scan included: the lidar plugs into the ESP32 board, which
publishes /scan itself.

    ros2 launch robot_bringup robot.launch.py

Only if the lidar is plugged into the Pi instead (see docs/hardware/lidar.md):
    ros2 launch robot_bringup robot.launch.py lidar:=true
    ros2 launch robot_bringup robot.launch.py lidar:=true lidar_port:=/dev/ttyACM0

Once the parts are in our printed chassis (and CHASSIS_PRINTED is 1 in the firmware):
    ros2 launch robot_bringup robot.launch.py chassis:=printed

Check it worked:
    ros2 topic echo /scan --once     # lidar is alive
    ros2 topic echo /odom --once     # ESP32 + agent are alive
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_bringup import printed_chassis

# Where the sensors sit, in metres: forward, left, up. Measured on Yahboom's car. Those of
# our printed chassis come from cad/params.py: see docs/hardware/chassis.md.
YAHBOOM = {
    ('base_footprint', 'base_link'): (0.0, 0.0, 0.05),
    ('base_link', 'laser_frame'): (-0.0046412, 0.0, 0.094079),
    ('base_link', 'imu_frame'): (-0.002999, -0.0030001, 0.031701),
}
NAMES = {'base_link': 'base_footprint_to_base_link',
         'laser_frame': 'base_link_to_laser',
         'imu_frame': 'base_link_to_imu'}


def sensor_positions(context):
    chassis = LaunchConfiguration('chassis').perform(context)
    transforms = {'yahboom': YAHBOOM, 'printed': printed_chassis.TRANSFORMS}[chassis]
    missing = [child for (_, child), at in transforms.items() if at is None]
    if missing:
        raise RuntimeError(
            f'chassis:=printed needs the position of {", ".join(missing)}. Fill in '
            'base_link, lidar and imu in cad/params.py and run scripts/robot_sizes.py')
    return [
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=NAMES[child],
            arguments=[*(str(v) for v in at), '0', '0', '0', parent, child],
        )
        for (parent, child), at in transforms.items()
    ]


def generate_launch_description():
    lidar = LaunchConfiguration('lidar')
    lidar_port = LaunchConfiguration('lidar_port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar', default_value='false',
            description='start the Pi-side MS200 driver. Leave false when '
                        'the lidar is plugged into the ESP32 board, which '
                        'publishes /scan itself'),
        DeclareLaunchArgument(
            'lidar_port', default_value='/dev/oradar',
            description='lidar serial device. /dev/oradar is the symlink made '
                        'by oradar.rules; fall back to /dev/ttyACM0 if the '
                        'udev rule is not installed'),
        DeclareLaunchArgument(
            'chassis', default_value='yahboom', choices=['yahboom', 'printed'],
            description='which chassis the parts are in: decides where the '
                        'lidar and IMU sit'),

        # Oradar/Orbbec MS200, for when it is plugged into the Pi over USB.
        # Off by default: ours plugs into the ESP32 board, which publishes
        # /scan, and running both would put two publishers on /scan.
        #
        # We start the driver's executable directly instead of including its own
        # ms200_scan.launch.py, for two reasons:
        #   1. That file is written in Foxy-era syntax (node_executable=,
        #      node_name=), which was REMOVED in Humble -- it raises TypeError.
        #   2. It also publishes its own base_link->lidar transform at 0.18 m,
        #      which would fight with the static transform below.
        #
        # frame_id is forced to laser_frame (the driver defaults to 'lidar') so
        # that the frame names are identical in simulation and on the hardware.
        Node(
            package='oradar_lidar',
            executable='oradar_scan',
            name='ms200',
            output='screen',
            condition=IfCondition(lidar),
            parameters=[{
                'device_model': 'MS200',
                'frame_id': 'laser_frame',
                'scan_topic': '/scan',
                'port_name': lidar_port,
                'baudrate': 230400,
                'angle_min': 0.0,
                'angle_max': 360.0,
                'range_min': 0.05,
                'range_max': 20.0,
                'clockwise': False,
                'motor_speed': 10,
            }],
        ),

        # The ESP32 publishes /odom_raw; this makes it look like the simulator.
        Node(
            package='robot_bringup',
            executable='odom_tf',
            name='odom_tf',
            output='screen',
        ),

        OpaqueFunction(function=sensor_positions),
    ])
