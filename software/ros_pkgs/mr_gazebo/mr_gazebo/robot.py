"""Gazebo용 로봇 설명 생성기.

실물 조립 기준 URDF(hardware/mobile_base/models/sim/mobile_robot.urdf, 2026-11-11)를 그대로 읽고
Gazebo에만 필요한 것을 덧붙인다. 링크·관절·치수·질량은 손대지 않는다.

- 바퀴: DiffDrive(바퀴 간격 0.264 m, 반지름 0.05 m — URDF 값). TF는 내지 않는다(실물처럼 EKF가 낸다).
- 캐스터: 차체 네 모서리에 마찰 없는 구(실물 캐스터 자리). 구동 바퀴가 무게를 받게 1 mm 띄운다.
- 센서: RPLIDAR C1(laser_link), IMU(imu_link), 앞 카메라 C920(camera_link), 탑뷰 C270(top_camera_link),
  발표 화면용 뒤따르는 카메라(base_link 뒤 위, 실물에는 없다).
- 팔: 관절마다 위치 제어기. 팔 데몬(maknae_arm --gz)이 실물 서보 대신 이 토픽에 각도를 낸다.
  팔 링크의 충돌은 뺀다(시각만). 물건은 집게가 닫힐 때 DetachableJoint로 붙인다.

    python3 -m mr_gazebo.robot > /tmp/maknae_gz.urdf
"""
from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

from mr_gazebo.world import OBJECTS

MODEL = 'maknae'
ARM_JOINTS = ['arm_shoulder_pan', 'arm_shoulder_lift', 'arm_elbow_flex', 'arm_wrist_flex', 'arm_wrist_roll', 'arm_gripper']
WHEEL_SEP = 0.264
WHEEL_R = 0.05


def asbuilt_urdf() -> Path:
    env = os.environ.get('MR_ASBUILT_URDF')
    if env:
        return Path(env).expanduser()
    here = Path(__file__).resolve()
    for parent in here.parents:          # 소스 트리와 install 트리 어느 쪽에서 불러도 리포 루트를 찾는다
        cand = parent / 'hardware' / 'mobile_base' / 'models' / 'sim' / 'mobile_robot.urdf'
        if cand.exists():
            return cand
    return Path('~/dev/mobile-robot/hardware/mobile_base/models/sim/mobile_robot.urdf').expanduser()


def _sensor_camera(name, topic, w, h, hfov, rate, frame, near=0.02, far=30.0) -> str:
    return (f'<sensor name="{name}" type="camera"><always_on>1</always_on><update_rate>{rate}</update_rate>'
            f'<visualize>false</visualize><topic>{topic}/image</topic><gz_frame_id>{frame}</gz_frame_id>'
            f'<camera><camera_info_topic>{topic}/camera_info</camera_info_topic><horizontal_fov>{hfov}</horizontal_fov>'
            f'<image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>'
            f'<clip><near>{near}</near><far>{far}</far></clip>'
            f'<noise><type>gaussian</type><mean>0</mean><stddev>0.004</stddev></noise></camera></sensor>')


def build() -> str:
    src = asbuilt_urdf()
    root = ET.parse(src).getroot()
    mesh_dir = (src.parent / '..' / 'meshes').resolve()
    for mesh in root.iter('mesh'):
        fn = mesh.get('filename', '')
        if fn.startswith('../meshes/'):
            mesh.set('filename', 'file://' + str(mesh_dir / fn[len('../meshes/'):]))
    # 팔·탑뷰 기둥·선반 링크의 충돌은 뺀다(물리를 가볍고 안정적으로). 차체 상자·바퀴·카메라는 남긴다.
    keep = {'base_link', 'left_wheel_link', 'right_wheel_link'}
    for link in root.findall('link'):
        if link.get('name') not in keep:
            for c in link.findall('collision'):
                link.remove(c)
    # 라이다 몸통 시각은 뺀다(gpu_lidar가 자기 몸통을 본다). 실물 C1은 몸통 밖에서 잰다.
    # gpu_lidar의 최소 거리는 0.36 m로 둔다: 차체 기둥(라이다에서 0.29~0.33 m)이 충돌 감시 정지 구역에 들어와
    # 늘 서 버린다. Nav2 코스트맵 · AMCL · SLAM은 실물 설정에서도 0.35 m 안쪽을 버리므로 달라지는 것은 충돌 감시뿐이다.
    for link in root.findall('link'):
        if link.get('name') == 'laser_link':
            for v in link.findall('visual'):
                link.remove(v)
    # 캐스터 네 개: 각자 링크로 둔다. URDF의 <gazebo reference> 마찰은 링크의 첫 충돌체에만 붙어서,
    # base_link에 충돌체로 더하면 캐스터가 기본 마찰(1)로 끌려 바퀴가 헛돈다(2026-11-28 확인: 실제 0.12 m에 바퀴 0.26 m).
    r = 0.03
    cz = -0.05 + r + 0.001
    CASTERS = (('fl', 0.215, 0.165), ('fr', 0.215, -0.165), ('rl', -0.165, 0.165), ('rr', -0.165, -0.165))
    for nm, x, y in CASTERS:
        link = ET.SubElement(root, 'link', name=f'caster_{nm}_link')
        for tag in ('visual', 'collision'):
            e = ET.SubElement(link, tag)
            ET.SubElement(e, 'origin', xyz='0 0 0', rpy='0 0 0')
            g = ET.SubElement(e, 'geometry')
            ET.SubElement(g, 'sphere', radius=str(r))
        ine = ET.SubElement(link, 'inertial')
        ET.SubElement(ine, 'origin', xyz='0 0 0', rpy='0 0 0')
        ET.SubElement(ine, 'mass', value='0.02')
        ET.SubElement(ine, 'inertia', ixx='7e-6', ixy='0', ixz='0', iyy='7e-6', iyz='0', izz='7e-6')
        j = ET.SubElement(root, 'joint', name=f'caster_{nm}_joint', type='fixed')
        ET.SubElement(j, 'parent', link='base_link')
        ET.SubElement(j, 'child', link=f'caster_{nm}_link')
        ET.SubElement(j, 'origin', xyz=f'{x} {y} {cz}', rpy='0 0 0')
    # 팔 관절 감쇠(위치 제어기가 속도로 몬다)
    for j in root.findall('joint'):
        if j.get('name') in ARM_JOINTS:
            dyn = j.find('dynamics')
            if dyn is None:
                dyn = ET.SubElement(j, 'dynamics')
            dyn.set('damping', '0.05')
            dyn.set('friction', '0.0')

    xml = ET.tostring(root, encoding='unicode')
    g = []
    g.append('<gazebo reference="base_link"><mu1>0.0</mu1><mu2>0.0</mu2></gazebo>')
    for nm, *_ in CASTERS:
        g.append(f'<gazebo reference="caster_{nm}_link"><mu1>0.0</mu1><mu2>0.0</mu2></gazebo>')
    for w in ('left_wheel_link', 'right_wheel_link'):
        g.append(f'<gazebo reference="{w}"><mu1>1.2</mu1><mu2>1.2</mu2><kp>1e6</kp><kd>100</kd><minDepth>0.001</minDepth></gazebo>')
    g.append('<gazebo reference="laser_link"><sensor name="lidar" type="gpu_lidar"><always_on>1</always_on>'
             '<update_rate>10</update_rate><visualize>false</visualize><topic>scan</topic><gz_frame_id>laser_link</gz_frame_id>'
             '<lidar><scan><horizontal><samples>480</samples><resolution>1</resolution>'
             f'<min_angle>{-math.pi:.6f}</min_angle><max_angle>{math.pi - 2 * math.pi / 480:.6f}</max_angle></horizontal></scan>'
             '<range><min>0.36</min><max>12.0</max><resolution>0.01</resolution></range>'
             '<noise><type>gaussian</type><mean>0</mean><stddev>0.008</stddev></noise></lidar></sensor></gazebo>')
    g.append('<gazebo reference="imu_link"><sensor name="imu" type="imu"><always_on>1</always_on><update_rate>100</update_rate>'
             '<topic>imu</topic><gz_frame_id>imu_link</gz_frame_id><imu>'
             '<angular_velocity>' + ''.join(f'<{a}><noise type="gaussian"><mean>0</mean><stddev>0.002</stddev></noise></{a}>' for a in 'xyz') +
             '</angular_velocity><linear_acceleration>' + ''.join(f'<{a}><noise type="gaussian"><mean>0</mean><stddev>0.02</stddev></noise></{a}>' for a in 'xyz') +
             '</linear_acceleration></imu></sensor></gazebo>')
    # C920: 수평 화각 67.6°(c920_calibration.yaml). 부담을 줄이려 같은 화각으로 960×540
    g.append('<gazebo reference="camera_link">' + _sensor_camera('front_camera', 'camera', 960, 540, 1.18, 15, 'camera_optical_frame') + '</gazebo>')
    # C270 탑뷰: 640×480, 수평 60°
    g.append('<gazebo reference="top_camera_link">' + _sensor_camera('top_camera', 'top_camera', 640, 480, 1.047, 10, 'top_camera_optical_frame', near=0.03) + '</gazebo>')
    # 발표 화면용: 로봇 왼쪽 뒤(뒤 1.3 m, 오른쪽 0.6 m), 높이 1.8 m에서 앞을 내려다봄(차체와 같이 움직인다).
    # 정뒤에 두면 탑뷰 기둥이 화면 한가운데를 가린다
    g.append('<gazebo reference="base_link"><sensor name="chase_camera" type="camera"><pose>-1.30 -0.62 1.80 0 0.64 0.40</pose>'
             '<always_on>1</always_on><update_rate>10</update_rate><visualize>false</visualize><topic>chase_camera/image</topic>'
             '<camera><horizontal_fov>1.25</horizontal_fov><image><width>1920</width><height>1080</height><format>R8G8B8</format></image>'
             '<clip><near>0.1</near><far>30</far></clip></camera></sensor></gazebo>')
    plugins = []
    plugins.append(f'''<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
      <wheel_separation>{WHEEL_SEP}</wheel_separation><wheel_radius>{WHEEL_R}</wheel_radius>
      <odom_publish_frequency>30</odom_publish_frequency><topic>/model/{MODEL}/cmd_vel</topic>
      <odom_topic>/model/{MODEL}/odometry</odom_topic><tf_topic>/model/{MODEL}/tf</tf_topic>
      <frame_id>odom</frame_id><child_frame_id>base_footprint</child_frame_id>
      <max_linear_acceleration>1.0</max_linear_acceleration><max_angular_acceleration>3.0</max_angular_acceleration>
    </plugin>''')
    plugins.append('<plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>')
    for j in ARM_JOINTS:
        plugins.append(f'''<plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>{j}</joint_name><topic>/{MODEL}/arm/{j}</topic><use_velocity_commands>true</use_velocity_commands>
      <p_gain>12</p_gain><i_gain>0</i_gain><d_gain>0</d_gain><cmd_max>6</cmd_max><cmd_min>-6</cmd_min><initial_position>0</initial_position>
    </plugin>''')
    for _label, model, *_ in OBJECTS:
        plugins.append(f'''<plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>arm_gripper_link</parent_link><child_model>{model}</child_model><child_link>link</child_link>
      <detach_topic>/{MODEL}/grasp/{model}/detach</detach_topic><attach_topic>/{MODEL}/grasp/{model}/attach</attach_topic>
      <output_topic>/{MODEL}/grasp/{model}/state</output_topic><suppress_child_warning>true</suppress_child_warning>
    </plugin>''')
    g.append('<gazebo>' + ''.join(plugins) + '</gazebo>')
    return xml.replace('</robot>', '\n'.join(g) + '\n</robot>')


if __name__ == '__main__':
    print(build())
