# Current simulation control-cycle time. observation_age is seconds (NaN if absent).
std_msgs/Header header
bool ready
bool offboard_active
bool heartbeat_published
bool setpoint_published
float64 observation_age
string reason
# Execution state: preview, tracking, holding, fault.
string state
