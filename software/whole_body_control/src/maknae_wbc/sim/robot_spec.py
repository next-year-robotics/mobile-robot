"""Procedural MjSpec builder upgrading the as-built Maknae mobile_robot.xml.

Reads the canonical as-built model (hardware/mobile_base/models/sim/mobile_robot.xml)
without duplicating STL meshes, and applies physics/sim2real upgrades:
  1. Pure robot spec (strips built-in floor/light so scenes compose freely).
  2. Clean collision bitmasks (robot links never self-lock; wheels, chassis, and
     gripper fingers all interact cleanly with floor and environment/handles).
  3. Caster vertical clearance (+1.2 mm) matching Maknae's spring-loaded drive pods
     so the two driven wheels carry ~80% of chassis weight and achieve real traction.
  4. Accurate multi-box SO-101 fixed & moving jaw colliders derived from the real
     STL cross-sections, preserving the finger pocket and curved hook tips for
     genuine contact-rich grasping (no DetachableJoint teleporting).
  5. Hardware-matched actuators: velocity-controlled diff-drive wheels (JGB37-520
     torque/speed limits) and STS3215 12V position servos with realistic torque caps.
  6. Tool frame `grasp_site` (+X forward, +Y left, +Z jaw-open) and declarative
     contact/joint sensors.
"""
from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

from maknae_wbc.config import DEFAULT_ROBOT_XML, RobotHardwareConfig

# Scene-wide collision bitmask contract
BIT_FLOOR = 1
BIT_ENV = 2
BIT_ROBOT_WHEEL = 4
BIT_ROBOT_BODY = 8
BIT_ROBOT_GRIPPER = 16

WHEEL_GEOMS = {"left_wheel_link_collision_0", "right_wheel_link_collision_0"}
CASTER_GEOMS = {
    "caster_support_0",
    "caster_support_1",
    "caster_support_2",
    "caster_support_3",
}


def load_maknae_robot_spec(
    hw_cfg: RobotHardwareConfig,
    robot_xml: str | Path | None = None,
    caster_clearance_m: float = 0.0012,
    include_freejoint: bool = True,
) -> mujoco.MjSpec:
    """Load and upgrade the as-built Maknae MJCF into a clean reusable MjSpec."""
    xml_path = Path(robot_xml) if robot_xml is not None else DEFAULT_ROBOT_XML
    spec = mujoco.MjSpec.from_file(str(xml_path))
    spec.modelname = "maknae_mobile_manipulator"

    # Make mesh paths absolute in memory so MjSpec.attach works from any CWD
    xml_dir = xml_path.parent.resolve()
    spec.meshdir = str(xml_dir)
    for mesh in spec.meshes:
        if mesh.file:
            resolved = (xml_dir / mesh.file).resolve()
            mesh.file = str(resolved)

    # Strip built-in scene ground & light so the robot is a pure reusable model
    for g in list(spec.geoms):
        if g.name == "ground":
            spec.delete(g)
    for light in list(spec.lights):
        spec.delete(light)

    if not include_freejoint:
        for j in list(spec.joints):
            if j.name == "floating_base":
                spec.delete(j)

    # Replace crude solid-brick gripper colliders with STL-matched multi-box jaws
    for gname in ("arm_gripper_link_collision_1", "arm_moving_jaw_so101_v1_link_collision_0"):
        geom = spec.geom(gname)
        if geom is not None:
            spec.delete(geom)

    # Set clean collision bitmasks, traction, and caster clearance on existing geoms
    for geom in spec.geoms:
        if geom.contype == 0 and geom.conaffinity == 0:
            geom.group = 2
            continue
        geom.group = 3
        if geom.name in WHEEL_GEOMS:
            geom.contype = BIT_ROBOT_WHEEL
            geom.conaffinity = BIT_FLOOR | BIT_ENV
            geom.condim = 4
            geom.friction = [1.35, 0.015, 0.001]
            geom.solref = [0.004, 1.0]
            geom.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]
            geom.rgba = [0.20, 0.75, 0.35, 0.45]
        elif geom.name in CASTER_GEOMS:
            geom.contype = BIT_ROBOT_WHEEL
            geom.conaffinity = BIT_FLOOR | BIT_ENV
            geom.condim = 3
            geom.friction = [0.02, 0.001, 0.0001]
            geom.priority = 1
            geom.solref = [0.005, 1.0]
            geom.pos = [geom.pos[0], geom.pos[1], geom.pos[2] + caster_clearance_m]
            geom.rgba = [0.25, 0.55, 0.90, 0.45]
        else:
            geom.contype = BIT_ROBOT_BODY
            geom.conaffinity = BIT_FLOOR | BIT_ENV
            geom.condim = 3
            geom.friction = [0.6, 0.01, 0.001]
            geom.solref = [0.005, 1.0]
            geom.rgba = [0.25, 0.65, 0.40, 0.35]

    # Add accurate SO-101 fixed-jaw housing + finger colliders (in arm_gripper_link)
    gripper_body = spec.body("arm_gripper_link")
    gripper_body.add_geom(
        name="arm_gripper_housing_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[-0.003, -0.002, -0.024],
        size=[0.032, 0.024, 0.024],
        group=3,
        mass=0.0,
        contype=BIT_ROBOT_BODY,
        conaffinity=BIT_FLOOR | BIT_ENV,
        condim=3,
        friction=[0.6, 0.01, 0.001],
        solref=[0.005, 1.0],
        rgba=[0.25, 0.65, 0.40, 0.35],
    )
    fixed_finger_specs = [
        ("arm_fixed_jaw_base_col", [-0.021, 0.0, -0.058], [0.009, 0.009, 0.012]),
        ("arm_fixed_jaw_mid_col", [-0.017, 0.0, -0.078], [0.007, 0.008, 0.010]),
        ("arm_fixed_jaw_tip_col", [-0.012, 0.0, -0.096], [0.005, 0.007, 0.009]),
    ]
    for name, pos, size in fixed_finger_specs:
        gripper_body.add_geom(
            name=name,
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=pos,
            size=size,
            group=3,
            mass=0.0,
            contype=BIT_ROBOT_GRIPPER,
            conaffinity=BIT_FLOOR | BIT_ENV,
            condim=4,
            friction=[1.5, 0.05, 0.002],
            solref=[0.004, 1.0],
            solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
            rgba=[0.90, 0.80, 0.15, 0.55],
        )

    # Add accurate SO-101 moving-jaw hub + finger colliders
    moving_jaw_body = spec.body("arm_moving_jaw_so101_v1_link")
    moving_jaw_body.add_geom(
        name="arm_moving_jaw_hub_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.000, -0.010, 0.019],
        size=[0.010, 0.016, 0.018],
        group=3,
        mass=0.0,
        contype=BIT_ROBOT_BODY,
        conaffinity=BIT_FLOOR | BIT_ENV,
        condim=3,
        friction=[0.6, 0.01, 0.001],
        solref=[0.005, 1.0],
        rgba=[0.95, 0.55, 0.15, 0.45],
    )
    moving_finger_specs = [
        ("arm_moving_jaw_base_col", [-0.001, -0.036, 0.019], [0.007, 0.012, 0.009]),
        ("arm_moving_jaw_mid_col", [-0.003, -0.056, 0.019], [0.006, 0.010, 0.008]),
        ("arm_moving_jaw_tip_col", [-0.008, -0.074, 0.019], [0.005, 0.009, 0.007]),
    ]
    for name, pos, size in moving_finger_specs:
        moving_jaw_body.add_geom(
            name=name,
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=pos,
            size=size,
            group=3,
            mass=0.0,
            contype=BIT_ROBOT_GRIPPER,
            conaffinity=BIT_FLOOR | BIT_ENV,
            condim=4,
            friction=[1.5, 0.05, 0.002],
            solref=[0.004, 1.0],
            solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
            rgba=[0.95, 0.55, 0.15, 0.55],
        )

    # Canonical tool-center grasp site between jaws:
    # +X forward along finger extension (-Z of arm_gripper_link),
    # +Y left along handle bar (+Y of arm_gripper_link),
    # +Z up along moving-jaw opening (+X of arm_gripper_link).
    gripper_body.add_site(
        name="grasp_site",
        pos=[0.002, 0.0, -0.076],
        xyaxes=[0.0, 0.0, -1.0, 0.0, 1.0, 0.0],
        size=[0.008],
        group=4,
        rgba=[0.95, 0.25, 0.25, 0.45],
    )

    # Joint dynamics (reflected gearbox inertia & damping for stability + realism)
    for wj_name in ("left_wheel_joint", "right_wheel_joint"):
        wj = spec.joint(wj_name)
        wj.armature = 0.02
        wj.damping[0] = 0.05

    for aj_name in hw_cfg.arm_joints:
        aj = spec.joint(aj_name)
        aj.armature = 0.008
        aj.damping[0] = 0.12

    gj = spec.joint(hw_cfg.gripper_joint)
    gj.armature = 0.005
    gj.damping[0] = 0.08

    # Replace actuators with hardware-matched velocity wheels + STS3215 position servos
    for act in list(spec.actuators):
        spec.delete(act)

    max_w = hw_cfg.max_wheel_radps
    tau_w = hw_cfg.wheel_torque_limit_nm
    for act_name, jnt_name in (
        ("left_wheel_velocity", "left_wheel_joint"),
        ("right_wheel_velocity", "right_wheel_joint"),
    ):
        act = spec.add_actuator(
            name=act_name,
            target=jnt_name,
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
        )
        act.set_to_velocity(kv=hw_cfg.wheel_velocity_kv)
        act.ctrllimited = True
        act.ctrlrange = [-max_w, max_w]
        act.forcelimited = True
        act.forcerange = [-tau_w, tau_w]

    for jnt_name, kp, kv, tau_lim in zip(
        hw_cfg.arm_joints, hw_cfg.arm_kp, hw_cfg.arm_kv, hw_cfg.arm_torque_limit_nm
    ):
        jnt = spec.joint(jnt_name)
        act = spec.add_actuator(
            name=f"{jnt_name}_position",
            target=jnt_name,
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
        )
        act.set_to_position(kp=kp, kv=kv)
        act.ctrllimited = True
        act.ctrlrange = list(jnt.range)
        act.forcelimited = True
        act.forcerange = [-tau_lim, tau_lim]

    gj = spec.joint(hw_cfg.gripper_joint)
    g_act = spec.add_actuator(
        name=f"{hw_cfg.gripper_joint}_position",
        target=hw_cfg.gripper_joint,
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
    )
    g_act.set_to_position(kp=hw_cfg.gripper_kp, kv=hw_cfg.gripper_kv)
    g_act.ctrllimited = True
    g_act.ctrlrange = list(gj.range)
    g_act.forcelimited = True
    g_act.forcerange = [-hw_cfg.gripper_torque_limit_nm, hw_cfg.gripper_torque_limit_nm]

    return spec


def build_kinematics_only_model(
    hw_cfg: RobotHardwareConfig,
    robot_xml: str | Path | None = None,
) -> mujoco.MjModel:
    """Compile a lightweight standalone Maknae MjModel for FK/Jacobian computation."""
    spec = load_maknae_robot_spec(hw_cfg=hw_cfg, robot_xml=robot_xml, include_freejoint=True)
    spec.option.timestep = 0.002
    spec.option.gravity = [0.0, 0.0, -9.81]
    return spec.compile()
