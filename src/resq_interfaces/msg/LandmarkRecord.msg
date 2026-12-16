string TENTATIVE=TENTATIVE
string CONFIRMED=CONFIRMED

string landmark_id
string landmark_type
geometry_msgs/PoseWithCovariance pose   # map frame
float32 position_uncertainty_m
float32 confidence
string status
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
uint32 observation_count
uint64 created_revision
bool first_observer_valid
geometry_msgs/Point first_observer   # camera position in map at the first observation
