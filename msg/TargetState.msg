# Armor model, in odom: panel k sits at center + radius[k % 2] * (cos(yaw + k*pi/2),
# sin(yaw + k*pi/2), 0) + (0, 0, z_offset[k % 2]). Panel 0 is the tracked one.
std_msgs/Header header            # stamp = when model is true, or clear decision time; frame_id = odom
builtin_interfaces/Time detection_stamp  # newest contributing detection's capture time

uint32 robot_track_id             # changes on robot switch, never plate handoff
float32 confidence                # accepted YOLO score decayed from capture to header.stamp, 0-1
geometry_msgs/Point center        # chassis centre, m
geometry_msgs/Vector3 velocity    # m/s
geometry_msgs/Vector3 acceleration  # m/s^2
float32[6] variance               # EKF diagonal (x,y,z,vx,vy,vz)
geometry_msgs/Point panel         # diagnostic: a measured panel position, m; not an aim point
float32 yaw                       # tracked panel's outward normal, rad, unwrapped
float32 yaw_rate                  # rad/s, CCW positive
float32 yaw_rate_variance
float32[2] radius                 # center to panel, m, per pair
float32[2] z_offset               # panel height above center.z, m, per pair
bool valid                        # tracker: usable model; manager: assigned model
bool type_c_based_patrol          # MCB may patrol on its own; set by mcb_relay
bool clear                        # explicit release; overrides valid
bool selected_track true          # tracker only: false once explicitly retired; true across empty frames
bool reset                        # tracker only: filter reset on this input
uint32 update_count               # tracker only: accepted captures since reset; never an assignment gate
builtin_interfaces/Time input_stamp  # tracker only: driving detection-frame stamp, including empty frames
