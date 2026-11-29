"""시작할 때 물건을 집게에서 떼어 두고 제자리에 놓는다.

DetachableJoint는 로봇이 생기자마자 물건을 붙인다(멀리 떨어진 채 붙어 물건이 튀거나 밀린다).
로봇이 생긴 뒤 몇 초 동안 모든 물건에 detach를 계속 보내고, 끝에 모든 물건을 world.py의 처음 자리로 옮긴다.
"""
from __future__ import annotations

import time

from gz.msgs10.empty_pb2 import Empty
from gz.transport13 import Node

from mr_gazebo.robot import MODEL
from mr_gazebo.world import OBJECTS, WORLD, object_home


def detach_all(seconds: float = 25.0) -> None:
    node = Node()
    pubs = [node.advertise(f'/{MODEL}/grasp/{m}/detach', Empty) for _l, m, *_ in OBJECTS]
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        for p in pubs:
            p.publish(Empty())
        time.sleep(0.05)


def place_home() -> None:
    import math
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    node = Node()
    for _l, m, *_ in OBJECTS:
        x, y, z, yaw = object_home(m)
        req = Pose(name=m)
        req.position.x, req.position.y, req.position.z = x, y, z + 0.005
        req.orientation.z, req.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        node.request(f'/world/{WORLD}/set_pose', req, Pose, Boolean, 2000)


def main():
    detach_all()
    place_home()


if __name__ == '__main__':
    main()
