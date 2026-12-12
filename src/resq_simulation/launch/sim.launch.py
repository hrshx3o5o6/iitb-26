"""Gazebo Harmonic world + RESQ robot + ROS bridge + robot_state_publisher."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = get_package_share_directory("resq_simulation")
    desc = get_package_share_directory("resq_robot_description")
    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    gz_args = PythonExpression(["'-r -s --headless-rendering ' if '", headless, "' == 'true' else '-r '"])
    robot_description = ParameterValue(Command(["xacro ", os.path.join(desc, "urdf", "resq.urdf.xacro")]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(sim, "worlds", "resq_disaster.sdf")),
        DeclareLaunchArgument("headless", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": [gz_args, world], "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-topic", "robot_description", "-name", "resq", "-x", "0.0", "-y", "0.0", "-z", "0.02"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(sim, "config", "bridge.yaml"), "use_sim_time": True}]),
    ])
