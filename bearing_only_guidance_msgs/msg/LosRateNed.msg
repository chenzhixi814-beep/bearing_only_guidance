# Truth evaluation reference in gazebo_world_ned at the snapshot sample time.
std_msgs/Header header
# rad; azimuth north toward east, elevation positive upward.
float64 azimuth
float64 elevation
# rad/s; NaN near vertical LOS (horizontal range / range <= 1e-6).
float64 azimuth_rate
float64 elevation_rate
bool angle_rates_valid
