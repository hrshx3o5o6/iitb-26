string NEAR=NEAR
string BESIDE=BESIDE
string INSIDE=INSIDE
string NORTH_OF=NORTH_OF
string SOUTH_OF=SOUTH_OF
string EAST_OF=EAST_OF
string WEST_OF=WEST_OF
string BEHIND=BEHIND

string clue_id
string source_survivor_id
string target_entity_type     # SURVIVOR
string landmark_type          # {RED,BLUE,GREEN,YELLOW}_{TANK,CONTAINER}
string spatial_relation       # NEAR | BESIDE | INSIDE | NORTH_OF | SOUTH_OF | EAST_OF | WEST_OF | BEHIND
float32 search_radius_m       # <= 0 means use the relation default
builtin_interfaces/Time received_at
string status
