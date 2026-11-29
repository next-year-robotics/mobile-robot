#!/usr/bin/env bash
# 실물 로봇 동적 주행 A/B 시험기 (RPi5에서 실행, ROS_DOMAIN_ID=0)
#
# 사용법:
#   ./run_real_drive_ab.sh baseline S4_01
#   ./run_real_drive_ab.sh fusion   S4_01
#   ./run_real_drive_ab.sh fusion_ff S1_01
#
# 안전 원칙:
#   - STM32 micro-ROS 펌웨어는 ROS_DOMAIN_ID=0 고정이므로 mr-booth.target 정지 후 도메인 0 사용.
#   - follow는 시작 시 비활성(enabled_on_start=false). 준비 확인 후 /follow/enable 호출.
#   - Xbox 패드 LB를 쥐면 수동 제어 즉시 개입, Ctrl+C 시 PGID 통째로 정지.
#   - 모든 토픽을 ~/tracking_runs/real_drive/<mode>_<tag>/bag 에 MCAP으로 녹화.
set -euo pipefail

MODE="${1:?사용법: $0 <baseline|fusion|fusion_ff> <run_tag>}"
TAG="${2:?사용법: $0 <baseline|fusion|fusion_ff> <run_tag>}"
OUT_DIR="$HOME/tracking_runs/real_drive/${MODE}_${TAG}"
mkdir -p "$OUT_DIR"

set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -u

export ROS_DOMAIN_ID=0
export PYTHONPATH="$HOME/tracking-venv/lib/python3.12/site-packages:${PYTHONPATH:-}"

echo "[1/4] mr-booth.target 및 잔여 프로세스 정지..."
sudo systemctl stop mr-booth.target "mr-booth@*.service" 2>/dev/null || true
pkill -x sllidar_node 2>/dev/null || true
sleep 1

PIDS=()
cleanup() {
  echo ""
  echo "[정지] 추종 비활성화 및 모든 노드 종료..."
  ros2 service call /follow/enable std_srvs/srv/SetBool "{data: false}" >/dev/null 2>&1 || true
  ros2 service call /follow_ff/enable std_srvs/srv/SetBool "{data: false}" >/dev/null 2>&1 || true
  for p in "${PIDS[@]}"; do
    kill -INT -- -"$p" 2>/dev/null || kill -INT "$p" 2>/dev/null || true
  done
  sleep 3
  for p in "${PIDS[@]}"; do
    kill -TERM -- -"$p" 2>/dev/null || kill -TERM "$p" 2>/dev/null || true
  done
  sleep 1
  for p in "${PIDS[@]}"; do
    kill -KILL -- -"$p" 2>/dev/null || kill -KILL "$p" 2>/dev/null || true
  done
  echo "[완료] 결과 저장: $OUT_DIR"
}
trap cleanup EXIT INT TERM

echo "[2/4] 베이스 + C920(15cm ID 0) + RPLIDAR C1 + Xbox 패드 기동 (mode=$MODE)..."
if [[ "$MODE" == "baseline" ]]; then
  setsid ros2 launch mr_bringup follow.launch.py \
    marker_id:=0 camera:=true lidar:=true base:=true ekf:=true teleop:=true \
    > "$OUT_DIR/bringup.log" 2>&1 &
  PIDS+=($!)
elif [[ "$MODE" == "fusion" || "$MODE" == "fusion_ff" ]]; then
  WITH_FOLLOW="true"
  FEEDFORWARD="false"
  if [[ "$MODE" == "fusion_ff" ]]; then
    WITH_FOLLOW="false"
    FEEDFORWARD="true"
  fi
  setsid ros2 launch mr_person real_drive_fusion.launch.py \
    marker_id:=0 camera:=true lidar:=true base:=true ekf:=true teleop:=true \
    det_model_path:="$HOME/tracking_models/yolo26n_320_ncnn_model" \
    reid_model_path:="$HOME/tracking_models/reid_osnet_x0_25_msmt17.onnx" \
    pose_model_path:="$HOME/tracking_models/yolo11n-pose_320.onnx" \
    classifier_params_path:="$HOME/tracking_models/identity_classifier_params_real.json" \
    schedule_mode:=adaptive \
    with_follow:="$WITH_FOLLOW" \
    feedforward:="$FEEDFORWARD" \
    enabled_on_start:=false \
    > "$OUT_DIR/bringup.log" 2>&1 &
  PIDS+=($!)
else
  echo "알 수 없는 모드: $MODE (baseline | fusion | fusion_ff)"
  exit 1
fi

sleep 6
echo "[3/4] MCAP rosbag2 녹화 시작 -> $OUT_DIR/bag"
setsid ros2 bag record -s mcap -o "$OUT_DIR/bag" \
  /tf /tf_static /odom /odometry/filtered /imu/data \
  /scan /aruco_detections /marker_track /target_track \
  /person_candidates /leg_candidates /target_fusion/debug \
  /cmd_vel_follow /cmd_vel_teleop /cmd_vel \
  > "$OUT_DIR/bag.log" 2>&1 &
PIDS+=($!)

echo "[4/4] 준비 완료! 추종 활성화 명령 (동일 서비스 /follow/enable):"
echo "  ROS_DOMAIN_ID=0 ros2 service call /follow/enable std_srvs/srv/SetBool \"{data: true}\""
echo "  (정지: {data: false}, 비상 정지: Xbox 패드 LB 또는 Ctrl+C)"
wait
