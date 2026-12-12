# One camera-derived observation. position is in the frame named by
# position.header.frame_id (the perception node publishes in `map`).
std_msgs/Header header
string detection_id
string class_label            # PERSON | RED_TANK | BLUE_CONTAINER
float32 confidence            # [0, 1]
geometry_msgs/PointStamped position
float32 position_uncertainty_m
string source_sensor          # e.g. camera+depth
