# Idle look point, never a target or a fire request: those ride TargetState.
# Wire layout and drop rules: UART_PROTOCOL.md.

std_msgs/Header header       # stamp = decision time; frame_id = odom
float32 x                    # m, raw aim odom
float32 y
float32 z                    # up

bool type_c_based_patrol     # true lets the MCB patrol on its own, false stops it
bool turn_to_hit             # true permits a firmware hit turn
