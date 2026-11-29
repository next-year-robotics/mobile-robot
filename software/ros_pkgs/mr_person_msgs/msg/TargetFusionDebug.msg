# target_fusion EKF 상태·신원 판정·넘어짐 보조 점수 진단 메시지 (frame_id: odom).
std_msgs/Header header

uint8 STATE_TRACKING_MARKER=0
uint8 STATE_TRACKING_FUSED=1
uint8 STATE_HOLDING=2
uint8 STATE_SEARCHING=3
uint8 STATE_LOST=4

uint8 state
float64 est_x
float64 est_y
float64 est_vx
float64 est_vy
float64 cov_xx
float64 cov_yy

float64 best_identity_prob
float64 best_mahalanobis2
float64 time_since_aruco_s
uint16 reacquire_streak

bool used_aruco
bool used_person
bool used_lidar

float32 fall_score
bool fall_suspected
float64 search_target_yaw
