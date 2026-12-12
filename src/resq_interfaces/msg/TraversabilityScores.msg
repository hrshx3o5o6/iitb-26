# Output of the trained RandomForest traversability classifier.
# Arrays are parallel, one entry per candidate action.
std_msgs/Header header
string model_version
string[] candidate_actions    # FORWARD | TURN_LEFT | TURN_RIGHT
string[] predicted_class      # SAFE | RESTRICTED | BLOCKED
float32[] safe_probability
float32[] blocked_probability
