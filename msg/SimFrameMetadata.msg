# stamp = simulation capture time of the state in this UART frame.
std_msgs/Header header
# When the complete frame reaches the bridge.
builtin_interfaces/Time delivery_time
# Nonzero, strictly increasing within a session.
uint64 frame_id
# Complete UART frame, including header and CRCs.
uint8[] frame
