# All states are sampled in one Gazebo PostUpdate, in gazebo_world_ned.
std_msgs/Header header
# Unique plugin lifetime identifier; changes on process restart.
string run_id
# Incremented on world reset/time rewind. Never pair different (run_id, epoch).
uint64 epoch
# Vehicle base_link inertial COM position/velocity, base_link FRD orientation.
simulation_interfaces/EntityState custom_drone
simulation_interfaces/EntityState target_point
simulation_interfaces/EntityState target_drone

# Per-entity validity. Missing/invalid state numeric fields are NaN, never stale.
bool custom_drone_valid
bool target_point_valid
bool target_drone_valid

# Host CLOCK_MONOTONIC at the Gazebo PostUpdate sample, in nanoseconds.
# Zero means unavailable. A recorded value is meaningful only in its live session.
uint64 capture_monotonic_ns
