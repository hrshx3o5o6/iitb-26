string UNVERIFIED=UNVERIFIED
string LOCATED=LOCATED
string APPROACHING=APPROACHING
string AWAITING_CONFIRMATION=AWAITING_CONFIRMATION
string RESCUED=RESCUED
string UNREACHABLE=UNREACHABLE
string STALE=STALE

string survivor_id
geometry_msgs/PoseWithCovariance pose   # map frame
float32 position_uncertainty_m
float32 detection_confidence
string status
string confirmation_id
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
uint32 observation_count
uint64 created_revision
