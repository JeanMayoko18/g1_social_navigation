# Acquisition time of the scan used for both path assessments.
builtin_interfaces/Time stamp

# Encounter that established the initial blocked path.
string encounter_id

uint8 UNKNOWN=0
uint8 BLOCKED=1
uint8 CLEAR=2
uint8 state

# Alternative path evaluated against this same scan.
string candidate_request_id
string candidate_path_id
bool candidate_avoids_hits