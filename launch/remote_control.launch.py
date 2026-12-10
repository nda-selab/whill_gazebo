
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = get_package_share_directory('whill_gazebo')
    exact_prefix = get_package_prefix('whill_exact_replay')

    world_file = os.path.join(gazebo_share, 'worlds', 'exact_replay_validation.sdf')
    model_path = os.path.join(gazebo_share, 'models')
    plugin_path = os.path.join(exact_prefix, 'lib')

    resource_path = os.pathsep.join(filter(None, [
        model_path, os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    ]))
    system_plugin_path = os.pathsep.join(filter(None, [
        plugin_path, os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')
    ]))

    # Gazebo Fortress
    gazebo = ExecuteProcess(
        cmd=['ign', 'gazebo', '-v', '4', '-r', world_file],
        output='screen',
        additional_env={
            'IGN_GAZEBO_RESOURCE_PATH': resource_path,
            'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': system_plugin_path,
        },
    )

    # Receive velocity commands from remote ROS 2 PC
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='remote_control_bridge',
        output='screen',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
        ],
        remappings=[
            ('/cmd_vel', '/sim/cmd_vel'),
        ],
    )

    return LaunchDescription([
        gazebo,
        bridge,
    ])
