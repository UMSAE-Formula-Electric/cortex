# Steering setpoint sent from the controller to the steering actuator.

std_msgs/Header header

# [rad] Target angle at the road wheels. Positive steers left (REP 103).
float32 angle

# [rad/s] Maximum rate to move toward the target. 0 means as fast as the actuator allows.
float32 angle_velocity
