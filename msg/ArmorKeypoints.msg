# One armor plate from the YOLO26 detector, in letterboxed network-input pixels.
# Keypoints: outer light-bar ends in the panel's own order seen from the front, top-left, top-right,
# bottom-right, bottom-left. A rolled panel keeps this order, so it can differ from image order.
std_msgs/Header header  # stamp = capture time of the source image; frame_id = colour camera frame

float32 center_x
float32 center_y
float32 size_x
float32 size_y
float32 confidence
int32 class_id
bool has_keypoints        # false for detect-only models
geometry_msgs/Point32[4] keypoints  # x, y network pixels; z = keypoint confidence 0-1
