# All states are sampled in one Gazebo PostUpdate, in gazebo_world_ned.
std_msgs/Header header
# Unique plugin lifetime identifier; changes on process restart.
string run_id
# Incremented on world reset/time rewind. Never pair different (run_id, epoch).
uint64 epoch
# X500 base_link inertial COM position/velocity, base_link FRD orientation.
simulation_interfaces/EntityState x500
simulation_interfaces/EntityState target_point
simulation_interfaces/EntityState target_drone
