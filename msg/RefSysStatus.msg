# stamp = when the MCB started sending the frame.
std_msgs/Header header

uint8  game_stage               # referee enum value
uint16 stage_time_remaining     # s
uint16 robot_hp
uint8  robot_id                 # red-team numbering for both teams (hero=1)
float32 delta_angle_got_hit_in  # rad from current chassis heading, CCW positive; 123 = none since last REF_SYS

bool is_on_blue_team
bool is_healing
bool is_in_reload_zone          # restoration or exchange zone RFID
bool is_in_center_zone          # central buff RFID
bool team_occupies_center
bool opponent_occupies_center
bool chassis_has_power
bool gimbal_has_power
