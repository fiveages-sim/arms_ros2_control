# three-point method
geometry_msgs/Pose midpoint
geometry_msgs/Pose endpoint
geometry_msgs/Pose right_midpoint
geometry_msgs/Pose right_endpoint

# parameter method
geometry_msgs/Point center
geometry_msgs/Vector3 axis
float64 rotate_angle
geometry_msgs/Point right_center
geometry_msgs/Vector3 right_axis
float64 right_rotate_angle

# motion limits
float64 max_linear_velocity
float64 max_linear_acceleration
float64 max_linear_jerk

float64 max_angular_velocity
float64 max_angular_acceleration
float64 max_angular_jerk

float64 duration

# options
bool use_three_point_method
bool use_slerp_for_orientation
bool time_mode
string frame_id
string arm_name
string ik_type
