# 카메라 1프레임의 사람 후보 하나 (방위·거리 추정 + ReID/하의 색 + 선택적 포즈).
uint16 track_hint_id

# 영상 픽셀 박스 [x1, y1, x2, y2]
float32 x1
float32 y1
float32 x2
float32 y2
float32 det_confidence

# base_footprint 기준 수평 방위각 [rad] (+좌측) 및 추정 거리 [m]
float64 bearing_rad
float64 range_m

uint8 RANGE_NONE=0
uint8 RANGE_FOOT=1
uint8 RANGE_WIDTH=2
uint8 range_source

# f5: 화면 경계 잘림 정도 [0.0..1.0]
float32 truncation_ratio

# L2-정규화 재식별 임베딩 (미실행 시 빈 배열)
float32[] reid_embedding

# f6: 하반신 HSV 정규화 히스토그램
float32[] lower_color_hist

# 선택적 포즈 관절 (COCO 17*3 flat [x, y, conf, ...], 미실행 시 빈 배열)
bool has_keypoints
float32[] keypoints_xyc

# 마커 영역 마스킹 적용 여부 (experiment_design 4.4)
bool marker_masked
