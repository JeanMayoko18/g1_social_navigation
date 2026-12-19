# Request negotiation for a blockage observed in the referenced mode state.
string supervisor_session_id
uint64 mode_revision
string encounter_id
string reason
bool human_blockage_confirmed
bool negotiation_can_free_passage
# Unique identifier for this dialogue request.
string request_id
# Admission deadline in ROS clock nanoseconds.
int64 valid_until_ns
# Required for SECOND_DETOUR_BLOCKED.
string navigation_goal_id
string start_request_id
string blockage_evidence_id