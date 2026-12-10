import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():

    # ============================================================
    # Package paths
    # ============================================================

    gazebo_share = get_package_share_directory('whill_gazebo')

    world_file = os.path.join(
        gazebo_share, 'worlds', 'whill_test_world.sdf'
    )

    model_path = os.path.join(gazebo_share, 'models')

    old_resource_path = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')

    resource_path = os.pathsep.join(
        path for path in [model_path, old_resource_path] if path
    )

    # ============================================================
    # Gazebo
    # ============================================================

    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-v', '4', '-r', world_file],
        output='screen',
        additional_env={
            'IGN_GAZEBO_RESOURCE_PATH': resource_path,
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

            # Velocity command: ROS -> Gazebo
            '/sim/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',

            # Wheel odometry
            '/sim/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',

            # Odometry transform
            '/sim/odom_tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',

            # IMU
            '/sim/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',

            # LiDAR point cloud
            '/sim/lidar/points@sensor_msgs/msg/PointCloud2'
            '[ignition.msgs.PointCloudPacked',

            # Ground truth
            '/model/whill_model_cr2/pose@tf2_msgs/msg/TFMessage'
            '[ignition.msgs.Pose_V',
        ],

        remappings=[
            ('/model/whill_model_cr2/pose', '/sim/ground_truth_pose'),
        ],
    )

    return LaunchDescription([
        gazebo,
        bridge,
    ])
