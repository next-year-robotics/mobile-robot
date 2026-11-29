#!/usr/bin/env python3
"""ROS 2 rosbag2(MCAP) -> §6 정량 지표 JSON 변환기 (단계 B Gazebo 시뮬 및 실물 공용).

실행:
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 software/tracking_eval/eval_bag.py --bag <bag_dir> --method fusion --out <metrics.json>
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

from tracking_eval.metrics import compute_run_metrics


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def evaluate_mcap_bag(
    bag_path: Path,
    method: str,
    scenario: str = 'unknown',
    track_topic: str | None = None,
) -> dict:
    from rclpy.serialization import deserialize_message
    import rosbag2_py
    from rosidl_runtime_py.utilities import get_message

    if track_topic is None:
        track_topic = '/marker_track' if method == 'baseline' else '/target_track'

    reader = rosbag2_py.SequentialReader()
    storage_opts = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id='mcap')
    conv_opts = rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr')
    reader.open(storage_opts, conv_opts)

    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    msg_classes = {}
    needed = {
        track_topic,
        '/target_fusion/debug',
        '/sim/gt/robot_pose',
        '/sim/gt/target_pose',
        '/sim/gt/distractors',
        '/sim/gt/event',
        '/odometry/filtered',
    }
    for tp in needed:
        if tp in topic_types:
            msg_classes[tp] = get_message(topic_types[tp])

    robot_pose = None
    target_pose = None
    distractors = []
    event = {'phase': 'walking', 'target_visible_cam': True, 'scenario': scenario}
    latest_track = None
    latest_debug = None

    samples = []
    last_emit_t = -1e9
    debug_state_names = {0: 'TRACKING_MARKER', 1: 'TRACKING_FUSED', 2: 'HOLDING', 3: 'SEARCHING', 4: 'LOST'}
    track_status_names = {0: 'LOST', 1: 'TRACKING', 2: 'HOLDING'}

    while reader.has_next():
        topic, raw, ts_ns = reader.read_next()
        if topic not in msg_classes:
            continue
        t = ts_ns * 1e-9
        msg = deserialize_message(raw, msg_classes[topic])

        if topic == '/sim/gt/robot_pose':
            robot_pose = (msg.pose.position.x, msg.pose.position.y, _quat_to_yaw(msg.pose.orientation))
        elif topic == '/odometry/filtered' and '/sim/gt/robot_pose' not in topic_types:
            robot_pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, _quat_to_yaw(msg.pose.pose.orientation))
        elif topic == '/sim/gt/target_pose':
            target_pose = (msg.pose.position.x, msg.pose.position.y)
        elif topic == '/sim/gt/distractors':
            distractors = [(p.position.x, p.position.y) for p in msg.poses]
        elif topic == '/sim/gt/event':
            try:
                event.update(json.loads(msg.data))
            except Exception:
                pass
        elif topic == track_topic:
            latest_track = msg
        elif topic == '/target_fusion/debug':
            latest_debug = msg

        # 20 Hz 정렬 샘플 생성
        if robot_pose is not None and target_pose is not None and (t - last_emit_t) >= 0.049:
            last_emit_t = t
            rx, ry, ryaw = robot_pose
            dx, dy = target_pose[0] - rx, target_pose[1] - ry
            c, s = math.cos(ryaw), math.sin(ryaw)
            tx_bf, ty_bf = c * dx + s * dy, -s * dx + c * dy
            gt_r = math.hypot(tx_bf, ty_bf)
            gt_b = math.atan2(ty_bf, tx_bf)

            est_r = None
            est_b = None
            state = 'LOST'
            tracked_distractor = False

            if latest_debug is not None and method != 'baseline':
                state = debug_state_names.get(int(latest_debug.state), 'LOST')
            elif latest_track is not None:
                state = track_status_names.get(int(latest_track.status), 'LOST')

            if latest_track is not None and state in ('TRACKING', 'TRACKING_MARKER', 'TRACKING_FUSED'):
                ex_bf, ey_bf = float(latest_track.x), float(latest_track.y)
                est_r = math.hypot(ex_bf, ey_bf)
                est_b = math.atan2(ey_bf, ex_bf)
                ex_o = rx + c * ex_bf - s * ey_bf
                ey_o = ry + s * ex_bf + c * ey_bf
                d_user = math.hypot(ex_o - target_pose[0], ey_o - target_pose[1])
                for dist_x, dist_y in distractors:
                    d_dist = math.hypot(ex_o - dist_x, ey_o - dist_y)
                    if d_dist < 0.45 and d_dist + 0.25 < d_user:
                        tracked_distractor = True
                        break

            samples.append({
                't': t,
                'gt_range_m': gt_r,
                'gt_bearing_rad': gt_b,
                'est_range_m': est_r,
                'est_bearing_rad': est_b,
                'state': state,
                'phase': event.get('phase', 'walking'),
                'target_visible': bool(event.get('target_visible_cam', True)),
                'tracked_is_distractor': tracked_distractor,
            })

    sc = str(event.get('scenario', scenario))
    run_id = str(event.get('run_id', bag_path.name))
    metrics = compute_run_metrics(samples, run_id=run_id, scenario=sc, method=method)
    return metrics.to_dict()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', type=Path, required=True)
    ap.add_argument('--method', choices=['baseline', 'fusion', 'fusion_ff'], required=True)
    ap.add_argument('--scenario', type=str, default='unknown')
    ap.add_argument('--track-topic', type=str, default=None)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    res = evaluate_mcap_bag(args.bag, args.method, args.scenario, args.track_topic)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(res, indent=2, ensure_ascii=False))
    print(json.dumps(res, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
