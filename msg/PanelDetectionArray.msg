# Published once per driving detection frame, including empty ones.
# stamp and frame_id = the driving Detection2DArray's, not the depth image's.
std_msgs/Header header

PanelDetection[] detections
