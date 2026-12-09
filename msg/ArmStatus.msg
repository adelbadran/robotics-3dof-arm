# Current state of the 3-DOF arm, published by the controller node.
Header header
float64[3] joint_angles        # rad, base / shoulder / elbow
float64[3] joint_velocities    # rad/s
geometry_msgs/Point end_effector_position
bool is_moving
