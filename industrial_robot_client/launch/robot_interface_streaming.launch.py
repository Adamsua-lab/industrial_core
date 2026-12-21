from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile

def generate_launch_description():
    params = ParameterFile(LaunchConfiguration('params_file'), allow_substs=True)
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip'),
        DeclareLaunchArgument('params_file', description='ROS 2 YAML with controller_joint_names and optional robot_description'),
        Node(package='industrial_robot_client', executable='robot_state',
             parameters=[params, {'robot_ip_address': LaunchConfiguration('robot_ip')}]),
        Node(package='industrial_robot_client', executable='motion_streaming_interface',
             parameters=[params, {'robot_ip_address': LaunchConfiguration('robot_ip')}]),
        Node(package='industrial_robot_client', executable='joint_trajectory_action', parameters=[params]),
    ])
