"""Full RESQ mission: Gazebo + SLAM Toolbox + Nav2 + RESQ nodes (+ optional RViz)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory("resq_bringup")
    cfg = os.path.join(bringup, "config")
    mission_cfg = LaunchConfiguration("mission_config")
    mission_id = LaunchConfiguration("mission_id")

    def resq(pkg, exe, name, extra=None):
        params = [mission_cfg] + ([extra] if extra else [])
        return Node(package=pkg, executable=exe, name=name, output="screen", parameters=params)

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("mission_id", default_value=""),
        DeclareLaunchArgument("mission_config", default_value=os.path.join(cfg, "resq.yaml")),
        DeclareLaunchArgument("world", default_value=os.path.join(
            get_package_share_directory("resq_simulation"), "worlds", "resq_disaster.sdf")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("resq_simulation"), "launch", "sim.launch.py")),
            launch_arguments={"headless": LaunchConfiguration("headless"), "world": LaunchConfiguration("world")}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")),
            launch_arguments={"slam_params_file": os.path.join(cfg, "slam_params.yaml"), "use_sim_time": "true"}.items()),
        TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")),
            launch_arguments={"params_file": os.path.join(cfg, "nav2_params.yaml"), "use_sim_time": "true",
                              "autostart": "true"}.items())]),
        resq("resq_semantic_memory", "memory_node", "semantic_memory", {"mission_id": mission_id}),
        resq("resq_perception", "perception_node", "perception"),
        resq("resq_ml_navigation", "traversability_node", "traversability_classifier"),
        resq("resq_rescue_adapter", "adapter_node", "rescue_adapter"),
        resq("resq_clue_resolver", "resolver_node", "clue_resolver"),
        resq("resq_exploration", "explorer_node", "frontier_explorer"),
        resq("resq_mission_manager", "mission_node", "mission_manager"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(bringup, "rviz", "resq.rviz")],
             parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
