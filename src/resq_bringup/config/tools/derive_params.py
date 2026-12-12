#!/usr/bin/env python3
"""Derive RESQ Nav2/SLAM params from the installed Jazzy defaults (run inside the container).

    python3 src/resq_bringup/config/tools/derive_params.py
"""
import os

import yaml

SHARE = "/opt/ros/jazzy/share"
OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ROBOT_RADIUS = 0.24
MAX_V, MAX_W = 0.22, 0.8


def set_sim_time(d):
    for v in d.values():
        if isinstance(v, dict):
            if "ros__parameters" in v:
                v["ros__parameters"]["use_sim_time"] = True
            else:
                set_sim_time(v)


nav = yaml.safe_load(open(f"{SHARE}/nav2_bringup/params/nav2_params.yaml"))
for key in ("amcl", "map_server", "map_saver", "loopback_simulator"):
    nav.pop(key, None)
c = nav["controller_server"]["ros__parameters"]
c["progress_checker"]["movement_time_allowance"] = 20.0
c["FollowPath"] = {
    "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
    "desired_linear_vel": MAX_V, "lookahead_dist": 0.6, "min_lookahead_dist": 0.3, "max_lookahead_dist": 0.9,
    "lookahead_time": 1.5, "transform_tolerance": 0.2, "use_velocity_scaled_lookahead_dist": False,
    "min_approach_linear_velocity": 0.05, "approach_velocity_scaling_dist": 0.6,
    "use_collision_detection": True, "max_allowed_time_to_collision_up_to_carrot": 1.0,
    "use_regulated_linear_velocity_scaling": True, "use_cost_regulated_linear_velocity_scaling": False,
    "regulated_linear_scaling_min_radius": 0.9, "regulated_linear_scaling_min_speed": 0.08,
    "use_rotate_to_heading": True, "rotate_to_heading_angular_vel": 0.6, "rotate_to_heading_min_angle": 0.785,
    "max_angular_accel": 2.0, "allow_reversing": False, "interpolate_curvature_after_goal": False,
}
for cm in ("local_costmap", "global_costmap"):
    p = nav[cm][cm]["ros__parameters"]
    p["robot_radius"] = ROBOT_RADIUS
    p["inflation_layer"].update({"inflation_radius": 0.45, "cost_scaling_factor": 4.0})
    layer = p.get("voxel_layer") or p.get("obstacle_layer")
    layer["scan"].update({"raytrace_max_range": 4.0, "obstacle_max_range": 3.5})
vs = nav["velocity_smoother"]["ros__parameters"]
vs.update({"max_velocity": [MAX_V, 0.0, MAX_W], "min_velocity": [-MAX_V, 0.0, -MAX_W],
           "max_accel": [1.0, 0.0, 1.5], "max_decel": [-1.0, 0.0, -1.5]})
# Slow search spins: perception skips frames above 0.3 rad/s (image/TF timing).
nav["behavior_server"]["ros__parameters"].update(
    {"max_rotational_vel": 0.2, "min_rotational_vel": 0.1, "rotational_acc_lim": 1.0})
set_sim_time(nav)
yaml.safe_dump(nav, open(os.path.join(OUT, "nav2_params.yaml"), "w"), sort_keys=False)

slam = yaml.safe_load(open(f"{SHARE}/slam_toolbox/config/mapper_params_online_async.yaml"))
s = slam["slam_toolbox"]["ros__parameters"]
s.update({"use_sim_time": True, "base_frame": "base_footprint", "odom_frame": "odom", "map_frame": "map",
          "scan_topic": "/scan", "mode": "mapping", "max_laser_range": 10.0, "map_update_interval": 2.0,
          "minimum_travel_distance": 0.2, "minimum_travel_heading": 0.2, "resolution": 0.05,
          "enable_interactive_mode": False, "transform_timeout": 0.2,
          # The corridor is featureless along x, and with correct wheel odometry (see the URDF wheel
          # collision note) scan matching alone stays consistent for a 15 min mission. In demo_002 a
          # loop closure on a map already distorted by the odometry fault shifted it ~0.7 m.
          "do_loop_closing": False})
yaml.safe_dump(slam, open(os.path.join(OUT, "slam_params.yaml"), "w"), sort_keys=False)
print("wrote nav2_params.yaml and slam_params.yaml")
