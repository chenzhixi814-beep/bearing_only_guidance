# Original simulation sample time; frame_id = body_guidance_c. Angles in radians.
std_msgs/Header header
string run_id
uint64 epoch
float64 q_beta
float64 q_alpha
bool valid
uint8 NOT_IMPLEMENTED=1
uint8 VALID=0
uint8 INVALID_GEOMETRY=2
uint8 TARGET_LOST=3
uint8 status
string reason
