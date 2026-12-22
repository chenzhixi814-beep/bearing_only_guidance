# Sampling time; frame_id=local_ned. Invalid floating fields are NaN.
std_msgs/Header header
# Observation receipt at the estimator, in the same simulation clock domain.
builtin_interfaces/Time receive_stamp
# Estimator computation/publication time; transport receipt remains separate.
builtin_interfaces/Time publish_stamp
string run_id
uint64 epoch
float64[3] los_ned
float64[3] los_rate_ned
float64 azimuth
float64 elevation
float64 azimuth_rate
float64 elevation_rate
float64[3] velocity_at_observation
builtin_interfaces/Time velocity_stamp
bool los_valid
bool rate_valid
bool velocity_valid
uint8 OK=0
uint8 TARGET_LOST=1
uint8 WAITING_ATTITUDE=2
uint8 WAITING_RATE=3
uint8 INPUT_TIMEOUT=4
uint8 RESET=5
uint8 INVALID_INPUT=6
uint8 status
string reason
# True when los_ned comes from the direction-only low-pass filter.
bool direction_only
