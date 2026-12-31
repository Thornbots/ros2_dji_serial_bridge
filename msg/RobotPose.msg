# stamp = when the MCB started sending the frame.
std_msgs/Header header

# x/y, velocity and head_yaw are raw aim odom; RELOCALIZE never changes them.
float32 x          # m
float32 y
float32 vel_x      # m/s
float32 vel_y
float32 head_pitch # rad, world aim pitch, down positive
float32 head_yaw   # rad, CCW positive, (-2pi, 2pi)

# Not on the wire: always 0 (UART_PROTOCOL.md "Proposed: POSE chassis yaw").
float32 chassis_yaw       # rad
float32 chassis_yaw_rate  # rad/s

# Source of x/y/vel_x/vel_y; head_pitch/head_yaw don't depend on it.
uint8 ODOM_PODS = 0
uint8 ODOM_DRIVETRAIN = 1       # degraded by wheel slip
uint8 ODOM_I2C_DEAD = 2         # x/y/vel have no source
uint8 ODOM_I2C_DEAD_DRIVETRAIN = 3

uint8 odom_status
