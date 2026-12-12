string NEAR=NEAR
string BESIDE=BESIDE
string INSIDE=INSIDE

string clue_id
string source_survivor_id
string target_entity_type     # SURVIVOR
string landmark_type          # RED_TANK | BLUE_CONTAINER
string spatial_relation       # NEAR | BESIDE | INSIDE
float32 search_radius_m       # <= 0 means use the relation default
builtin_interfaces/Time received_at
string status
