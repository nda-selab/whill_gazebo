import os
from ament_index_python.packages import get_package_share_directory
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

def create_static_tf(parent, child, pose):
    x, y, z, roll, pitch, yaw = pose
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'static_tf_{child}',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '--x', str(x),
            '--y', str(y),
            '--z', str(z),
            '--roll', str(roll),
            '--pitch', str(pitch),
            '--yaw', str(yaw),
            '--frame-id', parent,
            '--child-frame-id', child,
        ],
    )

def generate_launch_description():

    # ============================================================
    # Launch arguments
    # ============================================================

    publish_odom_tf = LaunchConfiguration('publish_odom_tf')

    launch_arguments = [
        DeclareLaunchArgument(
            'publish_odom_tf',
            default_value='true',
            description='Publish Gazebo odom -> base_link TF',
        ),
    ]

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
    # Dynamic TF bridge
    # ============================================================

    odom_tf_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='bridge_odom_tf',
        output='screen',
        condition=IfCondition(publish_odom_tf),
        arguments=[
            '/sim/odom_tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
        ],
        remappings=[
            ('/sim/odom_tf', '/tf'),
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
            'lidar',
            '/sim/lidar/points',
            'sensor_msgs/msg/PointCloud2',
            'ignition.msgs.PointCloudPacked',
            'os_lidar',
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
    # Static transforms
    # ============================================================

    static_tf_configs = [
        ('base_link', 'os_sensor',
         (0.00, 0.00, 0.70, 0.0, 0.0, 0.0)),

        ('os_sensor', 'os_imu',
         (0.00, 0.00, 0.00, 0.0, 0.0, 0.0)),

        ('os_sensor', 'os_lidar',
         (0.00, 0.00, 0.08, 0.0, 0.0, 0.0)),

        ('base_link', 'laser_front',
         (0.70, 0.00, 0.05, 0.0, 0.0, 0.0)),

        ('base_link', 'laser_left',
         (0.40, 0.30, 0.30, 0.0, 1.57079632679, 1.57079632679)),

        ('base_link', 'laser_right',
         (0.40, -0.30, 0.30, 1.57079632679, 0.0, -1.57079632679)),

        ('base_link', 'base_footprint',
         (0.00, 0.00, -0.1325, 0.0, 0.0, 0.0)),
    ]

    static_tfs = [
        create_static_tf(*config)
        for config in static_tf_configs
    ]

    # ============================================================
    # Launch
    # ============================================================

    return LaunchDescription([
        *launch_arguments,
        gazebo,
        bridge,
        odom_tf_bridge,
        *sensor_bridges,
        *static_tfs,
    ])