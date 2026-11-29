"""Isolated tracking range. World and odom share their origin."""

from math import cos, sin, radians
from .world import aruco_bits, visual


def movable(name, parts, x=1.6, y=0):
    return (
        f'<model name="{name}"><pose>{x} {y} 0 0 0 0</pose><link name="link">'
        "<gravity>false</gravity>" + "".join(parts) + "</link></model>"
    )


def person(name, size=0.15, height=0.70, same=True, marker_angle=0, shade=1.0):
    color = (0.12, 0.22, 0.55) if same else (0.72, 0.18, 0.06)
    color = tuple(v * shade for v in color)
    parts = [
        visual("body", "box", (0.26, 0.39, 0.84), color, (0, 0, 0.93, 0, 0, 0)),
        visual("head", "sphere", 0.14, (0.8, 0.63, 0.49), (0, 0, 1.49, 0, 0, 0)),
    ]
    if name == "target":
        cell = size / 6
        angle = radians(marker_angle)
        # Place the board outside the corresponding torso face.
        thickness = 0.13 * abs(cos(angle)) + 0.195 * abs(sin(angle))

        def board_pose(offset, lateral, z):
            x = -thickness - offset
            return (
                x * cos(angle) - lateral * sin(angle),
                x * sin(angle) + lateral * cos(angle),
                z,
                0,
                0,
                angle,
            )

        parts.append(
            visual(
                "board",
                "box",
                (0.003, 8 * cell, 8 * cell),
                (1, 1, 1),
                board_pose(0.003, 0, height),
            )
        )
        for r, c in zip(*aruco_bits(0).nonzero()):
            parts.append(
                visual(
                    f"cell{r}_{c}",
                    "box",
                    (0.002, cell, cell),
                    (0.01, 0.01, 0.01),
                    board_pose(0.006, (2.5 - c) * cell, height + (2.5 - r) * cell),
                )
            )
    models = [movable(name, parts)]
    for side in (-1, 1):
        models.append(
            movable(
                f"{name}_leg{side}",
                [visual("shin", "cyl", (0.06, 0.56), color, (0, 0, 0.28, 0, 0, 0))],
                y=0.13 * side,
            )
        )
    return "".join(models)


def body_poses(name, pose, stride, pitch=0, roll=0, z=0):
    x, y, yaw = pose
    yield name, (x, y, z, roll, pitch, yaw)
    for side in (-1, 1):
        dx, dy = side * stride, side * 0.13
        yield (
            f"{name}_leg{side}",
            (
                x + dx * cos(yaw) - dy * sin(yaw),
                y + dx * sin(yaw) + dy * cos(yaw),
                z,
                roll,
                pitch,
                yaw,
            ),
        )


def world(models, variable_light=False):
    systems = ["Physics", "UserCommands", "SceneBroadcaster", "Sensors", "Imu"]
    filenames = ["physics", "user-commands", "scene-broadcaster", "sensors", "imu"]
    plugins = "".join(
        f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{s}"/>'
        for f, s in zip(filenames, systems)
    )
    ground = '<model name="floor"><static>true</static><link name="link">'
    plane = (
        "<geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>"
    )
    ground += f'<collision name="floor">{plane}</collision><visual name="floor">{plane}</visual></link></model>'
    ambient = ".035 .035 .035" if variable_light else ".85 .85 .85"
    if variable_light:
        models += (
            '<light type="directional" name="key"><direction>1 .2 -.8</direction>'
            "<diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular></light>"
        )
    return (
        f'<sdf version="1.9"><world name="house">{plugins}<physics name="default" type="ignored">'
        "<max_step_size>0.005</max_step_size><real_time_factor>1</real_time_factor></physics>"
        f"<scene><ambient>{ambient} 1</ambient><background>.5 .5 .5 1</background></scene>"
        f"{ground}{models}</world></sdf>"
    )


def move(node, placements):
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.boolean_pb2 import Boolean

    msg = Pose_V()
    for name, (x, y, z, r, p, a) in placements:
        pose = msg.pose.add(name=name)
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        cr, sr, cp, sp, ca, sa = (
            cos(r / 2),
            sin(r / 2),
            cos(p / 2),
            sin(p / 2),
            cos(a / 2),
            sin(a / 2),
        )
        q = pose.orientation
        q.w, q.x, q.y, q.z = (
            cr * cp * ca + sr * sp * sa,
            sr * cp * ca - cr * sp * sa,
            cr * sp * ca + sr * cp * sa,
            cr * cp * sa - sr * sp * ca,
        )
    ok, answer = node.request(
        "/world/house/set_pose_vector", msg, Pose_V, Boolean, 2500
    )
    return ok and answer.data


def switch_light(node, dim):
    from gz.msgs10.light_pb2 import Light
    from gz.msgs10.boolean_pb2 import Boolean

    msg = Light(name="key", type=Light.DIRECTIONAL, is_light_off=dim, intensity=1.0)
    msg.direction.x, msg.direction.y, msg.direction.z = 1.0, 0.2, -0.8
    msg.diffuse.r, msg.diffuse.g, msg.diffuse.b, msg.diffuse.a = 1.0, 1.0, 1.0, 1.0
    ok, answer = node.request("/world/house/light_config", msg, Light, Boolean, 2000)
    if not ok or not answer.data:
        raise RuntimeError("Gazebo light update failed")
