import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_sensor_bridge(name, topic, ros_type, gz_type, frame_id):
    return Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'bridge_{name}',
        output='screen',
        arguments=[f'{topic}@{ros_type}[{gz_type}'],
        parameters=[{'override_frame_id': frame_id}],
    )

def generate_launch_description():

    # ============================================================
    # Package paths
    # ============================================================

    gazebo_share = get_package_share_directory('whill_gazebo')
    world_file = os.path.join(gazebo_share, 'worlds', 'whill_test_world.sdf')
    model_path = os.path.join(gazebo_share, 'models')
    old_resource_path = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    resource_path = os.pathsep.join(path for path in [model_path, old_resource_path] if path)
    plugin_dir = os.path.join(get_package_prefix('whill_gazebo'), 'lib')
    old_plugin_path = os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')
    plugin_path = os.pathsep.join(path for path in [plugin_dir, old_plugin_path] if path)

    # ============================================================
    # Gazebo
    # ============================================================

    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-v', '4', '-r', world_file],
        output='screen',
        additional_env={
            'IGN_GAZEBO_RESOURCE_PATH': resource_path,
            'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': plugin_path,
        },
    )

    # ============================================================
    # ROS-Gazebo bridge
    # ============================================================

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='whill_sim_bridge',
        output='screen',
        arguments=[
            # Simulation clock
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            # Velocity command
            '/sim/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            # Wheel odometry
            '/sim/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            # Ground truth
            '/model/whill_model_cr2/pose@tf2_msgs/msg/TFMessage'
            '[ignition.msgs.Pose_V',
        ],
        remappings=[
            ('/model/whill_model_cr2/pose', '/sim/ground_truth_pose'),
        ],
    )

    # ============================================================
    # Sensor bridges
    # ============================================================

    sensor_configs = [
        (
            'imu',
            '/sim/imu',
            'sensor_msgs/msg/Imu',
            'ignition.msgs.IMU',
            'os_imu',
        ),
        (
            'lidar_raw',
            '/sim/lidar/raw/points',
            'sensor_msgs/msg/PointCloud2',
            'ignition.msgs.PointCloudPacked',
            'os_lidar_sector',
        ),
    ]

    for position in ['front', 'left', 'right']:
        sensor_configs.append((
            f'urg_{position}',
            f'/sim/urg_{position}/scan',
            'sensor_msgs/msg/LaserScan',
            'ignition.msgs.LaserScan',
            f'laser_{position}',
        ))

    sensor_bridges = [
        create_sensor_bridge(*config)
        for config in sensor_configs
    ]

    # ============================================================
    # Ouster LiDAR emulator
    # ============================================================

    ouster_lidar_emulator = Node(
        package='whill_gazebo',
        executable='ouster_lidar_emulator.py',
        name='ouster_lidar_emulator',
        output='screen',
        parameters=[
            os.path.join(
                gazebo_share, 'config', 'ouster_lidar_params.yaml'
            ),
        ],
    )

    # ============================================================
    # Launch
    # ============================================================

    return LaunchDescription([
        gazebo,
        bridge,
        *sensor_bridges,
        ouster_lidar_emulator,
    ])