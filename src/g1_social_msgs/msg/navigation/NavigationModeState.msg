# Current navigation mode committed by the OM supervisor.
builtin_interfaces/Time stamp
string supervisor_session_id
uint64 revision
string mode
string encounter_id
string reason
# Person confirmed by N-B when this social encounter began.
# Empty strings and generation zero mean no confirmed identity.
string initial_tracking_session_id
string initial_person_id
uint64 initial_identity_generation
# Request that caused entry into N-D. Empty for unrelated transitions.
string dialogue_request_id
