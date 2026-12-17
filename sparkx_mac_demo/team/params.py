"""Every tunable number of the team stack in one place (the demo's stand-in for team.yaml)."""

PARAMS = {
    # perception
    "thermal_person_min_k": 300.5,     # warm-blob threshold (ambient ~298 K, sensor noise 0.3 K)
    "thermal_fire_min_k": 620.0,       # saturated blobs: the camera tops out at 653 K
    "blob_min_px": 25,
    "fire_min_px": 40,
    "survivor_p_min": 0.5,
    "body_half_depth_m": 0.25,         # depth measures the front surface; add half the body depth
    "aruco_max_range_m": 8.0,          # tags smaller than ~14 px are not decoded reliably
    "tag_size_m": 0.825,

    # memory
    "fuse_radius_m": 2.0,              # detections this close to a record are the same person
    "rescued_match_radius_m": 6.0,     # survivors are >= 7 m apart: anything this close to a rescued one is that one
    "confirm_obs": 2,                  # observations before a candidate is approached
    "search_radius_m": 4.0,            # clue search circle: person offset rounding + map drift margin
    "fire_keepout_m": 3.4,             # 2.5 m hazard radius + margin (RULES: stay >= 3.4 m from fire centres)

    # planning and control
    "robot_radius_m": 0.65,
    "grid_res_m": 0.25,
    "lidar_free_step_m": 0.2,
    "replan_period_s": 3.0,
    "cruise_speed_mps": 0.6,
    "max_speed_mps": 1.0,
    "max_yaw_rps": 1.5,
    "lookahead_m": 1.0,

    # mission
    "standoff_m": 1.5,                 # where the rover waits before the 2 m rescue zone
    "dwell_s": 2.5,                    # stand still at least 2 s before reporting
    "look_spin_s": 6.5,                # one full turn at about 1 rad/s to let the camera sweep
    "clue_timeout_s": 300.0,
    "investigate_timeout_s": 60.0,
    "base_zone_goal_m": 1.0,
    "return_margin_s": 45.0,
}
