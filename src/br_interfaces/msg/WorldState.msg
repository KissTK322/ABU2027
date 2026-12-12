# published on /br/world, on change + 1 Hz, depth 1, transient_local
builtin_interfaces/Time stamp
float32 match_time            # s since start
uint8 team
uint8 br_tier                 # tier state of the autonomy (events, docs D5.4)
bool localization_suspect     # z disagrees with br_tier for a long time, warning only
geometry_msgs/Pose2D br_pose
uint8[] carry                 # block types
bool carrying_mustika
SpotState[] spots
uint8 transfer_earth
uint8 transfer_sky
bool mandate_met
uint8 mustika_state
int32 score_estimate
string current_task           # e.g. "PLACE L1_own_S layer1"
string decision_why           # reason of the last planner decision (Decision::why)
