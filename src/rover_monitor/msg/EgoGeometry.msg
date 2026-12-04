# The rover's outline for the Control Center's ego view, read from the URDF
# (/robot_description). Everything in base_link.
bool valid                # false until a URDF has been read
string robot_name
EgoWheel[] wheels
# Body: the boxes of base_link's collision model, as one rectangle.
bool has_body
float32 body_min_x
float32 body_max_x
float32 body_min_y
float32 body_max_y
float32 wheelbase_m       # front axle to rear axle; 0 when unknown
float32 max_steer_rad     # smallest steering joint limit; 0 when unknown
