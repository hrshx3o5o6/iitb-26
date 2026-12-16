"""Full RESQ mission: Gazebo + SLAM Toolbox + Nav2 + RESQ nodes (+ optional RViz, optional rosbridge for the web viewer)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Topics the web viewer's Live tab reads. Browsers may subscribe to these only; publishing, services and params are off.
VIEWER_TOPICS = ["/map", "/tf", "/scan", "/plan", "/resq/markers", "/resq/mission_state", "/resq/events"]


def generate_launch_description():
    bringup = get_package_share_directory("resq_bringup")
    cfg = os.path.join(bringup, "config")
    mission_cfg = LaunchConfiguration("mission_config")
    mission_id = LaunchConfiguration("mission_id")

    def resq_nodes(context):
        overlay = context.perform_substitution(LaunchConfiguration("mission_overlay"))
        if overlay and not os.path.isfile(overlay):
            raise RuntimeError(f"mission_overlay file does not exist: {overlay}")

        def resq(pkg, exe, name, extra=None):
            # The overlay uses the same node keys as resq.yaml and comes after it, so its values win.
            params = [mission_cfg] + ([overlay] if overlay else []) + ([extra] if extra else [])
            return Node(package=pkg, executable=exe, name=name, output="screen", parameters=params)

        return [
            resq("resq_semantic_memory", "memory_node", "semantic_memory", {"mission_id": mission_id}),
            resq("resq_perception", "perception_node", "perception"),
            resq("resq_ml_navigation", "traversability_node", "traversability_classifier"),
            resq("resq_rescue_adapter", "adapter_node", "rescue_adapter"),
            resq("resq_clue_resolver", "resolver_node", "clue_resolver"),
            resq("resq_exploration", "explorer_node", "frontier_explorer"),
            resq("resq_mission_manager", "mission_node", "mission_manager"),
        ]

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("rosbridge", default_value="false"),
        DeclareLaunchArgument("rosbridge_port", default_value="9090"),
        DeclareLaunchArgument("mission_id", default_value=""),
        DeclareLaunchArgument("mission_config", default_value=os.path.join(cfg, "resq.yaml")),
        DeclareLaunchArgument("mission_overlay", default_value=""),   # optional parameter file applied after mission_config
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
        OpaqueFunction(function=resq_nodes),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(bringup, "rviz", "resq.rviz")],
             parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz"))),
        Node(package="rosbridge_server", executable="rosbridge_websocket", name="rosbridge_websocket", output="log",
             parameters=[{"port": ParameterValue(LaunchConfiguration("rosbridge_port"), value_type=int), "address": "",
                          "topics_sub_glob": "[" + ", ".join(f"'{t}'" for t in VIEWER_TOPICS) + "]",
                          "topics_pub_glob": "[]", "services_glob": "[]", "params_glob": "[]"}],
             condition=IfCondition(LaunchConfiguration("rosbridge"))),
    ])
