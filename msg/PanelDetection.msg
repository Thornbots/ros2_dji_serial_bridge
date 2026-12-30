std_msgs/Header header  # stamp = driving detection frame capture time; frame_id = camera frame

geometry_msgs/Point32[4] corners  # TL,TR,BR,BL, frame_id's axes, m; light-bar ends when has_normal
geometry_msgs/Point32 center      # deprojected bbox centre
float32 depth_m
float32 confidence                # best hypothesis score
int32 class_id                    # -1 if none
geometry_msgs/Vector3 normal      # unit, pointing out of the target robot
bool has_normal                   # false: normal unmeasured (box-only detector), ignore it
float32 normal_yaw_std            # rad, 1-sigma of the normal's yaw about the camera's up axis
uint32 robot_track_id             # 0 until target_selector groups it
