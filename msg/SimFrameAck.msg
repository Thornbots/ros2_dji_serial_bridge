# stamp = ROS time this result was emitted, not capture time.
std_msgs/Header header
# 0 = failed before the metadata was identified.
uint64 frame_id
# The ROS publish call returned; says nothing about subscribers.
bool published
# Empty on success. A failure latches until the bridge restarts.
string reason
