"""Procedural MjSpec scene builder for Maknae whole-body drawer manipulation.

Composes:
  - Clean indoor wooden room floor & walls (matching Maknae house aesthetic)
  - Audited heavy cabinet_drawer asset (with configurable slide friction/damping/mass)
  - Upgraded as-built Maknae mobile manipulator (diff-drive base + SO-101 arm)
  - Declarative gripper-to-drawer contact sensors & multi-view cameras
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from maknae_wbc.config import DEFAULT_CABINET_XML, DEFAULT_ROBOT_XML, WBCConfig
from maknae_wbc.sim.robot_spec import (
    BIT_ENV,
    BIT_FLOOR,
    BIT_ROBOT_BODY,
    BIT_ROBOT_GRIPPER,
    BIT_ROBOT_WHEEL,
    load_maknae_robot_spec,
)


@dataclass(frozen=True)
class SceneOverrides:
    """Runtime-tunable physical parameters (used by Studio UI and RL domain randomization)."""

    drawer_frictionloss_n: float | None = None
    drawer_damping_ns_per_m: float | None = None
    drawer_mass_scale: float = 1.0
    arm_torque_scale: float = 1.0
    wheel_friction: float = 1.35
    cabinet_x_m: float | None = None
    cabinet_y_m: float | None = None
    robot_init_x_m: float | None = None
    robot_init_y_m: float | None = None
    robot_init_yaw_rad: float | None = None


def build_drawer_scene_spec(
    cfg: WBCConfig,
    overrides: SceneOverrides | None = None,
    robot_xml: str | Path | None = None,
    cabinet_xml: str | Path | None = None,
) -> mujoco.MjSpec:
    """Assemble the complete MuJoCo scene MjSpec for whole-body drawer opening."""
    ov = overrides or SceneOverrides()
    # Start from the upgraded as-built Maknae robot spec so robot stays the first
    # body (optimal sparse Cholesky hub ordering), keeps canonical ROS/URDF joint
    # names without prefix mangling, and serializes cleanly via spec.to_xml().
    spec = load_maknae_robot_spec(hw_cfg=cfg.robot, robot_xml=robot_xml)
    spec.modelname = "maknae_whole_body_drawer_scene"
    spec.compiler.degree = False
    spec.compiler.autolimits = True

    # Apply wheel friction & arm torque overrides if requested
    for wname in ("left_wheel_link_collision_0", "right_wheel_link_collision_0"):
        wg = spec.geom(wname)
        if wg is not None:
            wg.friction = [ov.wheel_friction, 0.015, 0.001]
    if ov.arm_torque_scale != 1.0:
        for jname in cfg.robot.arm_joints:
            act = spec.actuator(f"{jname}_position")
            if act is not None:
                lo, hi = act.forcerange
                act.forcerange = [lo * ov.arm_torque_scale, hi * ov.arm_torque_scale]

    rx = ov.robot_init_x_m if ov.robot_init_x_m is not None else cfg.drawer_task.robot_init_x_m
    ry = ov.robot_init_y_m if ov.robot_init_y_m is not None else cfg.drawer_task.robot_init_y_m
    ryaw = ov.robot_init_yaw_rad if ov.robot_init_yaw_rad is not None else cfg.drawer_task.robot_init_yaw_rad
    base_body = spec.body("base_link")
    base_body.pos = [rx, ry, 0.05]
    base_body.quat = [math.cos(0.5 * ryaw), 0.0, 0.0, math.sin(0.5 * ryaw)]

    # Physics options: implicitfast + elliptic friction cones for crisp grasping & traction
    spec.option.timestep = cfg.control.sim_dt_s
    spec.option.gravity = [0.0, 0.0, -9.81]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    spec.option.iterations = 80
    spec.option.ls_iterations = 20

    # Single visual block: high-res offscreen framebuffer & studio lighting
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 720
    spec.visual.headlight.ambient = [0.35, 0.35, 0.37]
    spec.visual.headlight.diffuse = [0.65, 0.65, 0.63]
    spec.visual.headlight.specular = [0.15, 0.15, 0.15]

    # Floor & room textures / materials
    spec.add_texture(
        name="indoor_skybox",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.84, 0.88, 0.93],
        rgb2=[0.52, 0.57, 0.64],
        width=256,
        height=256,
    )
    floor_tex = spec.add_texture(
        name="floor_checker",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        rgb1=[0.74, 0.63, 0.50],
        rgb2=[0.69, 0.58, 0.45],
        width=256,
        height=256,
    )
    floor_mat = spec.add_material(
        name="wood_floor_mat",
        texrepeat=[10.0, 10.0],
        texuniform=True,
        roughness=0.65,
        metallic=0.0,
    )
    floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = floor_tex.name

    spec.add_material(
        name="room_wall_mat",
        rgba=[0.91, 0.89, 0.85, 1.0],
        roughness=0.85,
        metallic=0.0,
    )
    spec.add_material(
        name="room_skirting_mat",
        rgba=[0.42, 0.31, 0.22, 1.0],
        roughness=0.70,
        metallic=0.0,
    )

    # Lights
    spec.worldbody.add_light(
        name="sun_key",
        pos=[0.5, -2.0, 3.2],
        dir=[0.1, 0.5, -0.85],
        diffuse=[0.85, 0.83, 0.78],
        specular=[0.25, 0.25, 0.25],
        castshadow=True,
    )
    spec.worldbody.add_light(
        name="fill_light",
        pos=[-1.5, 2.0, 2.5],
        dir=[0.5, -0.5, -0.7],
        diffuse=[0.35, 0.38, 0.42],
        castshadow=False,
    )

    # Floor plane (bit 0)
    spec.worldbody.add_geom(
        name="floor",
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[4.0, 4.0, 0.05],
        material="wood_floor_mat",
        contype=BIT_FLOOR,
        conaffinity=BIT_ENV | BIT_ROBOT_WHEEL | BIT_ROBOT_BODY | BIT_ROBOT_GRIPPER,
        condim=4,
        friction=[1.2, 0.015, 0.001],
        solref=[0.004, 1.0],
        group=0,
    )

    # Subtle room back & side walls (out of robot workspace, frames the home room)
    cab_x = ov.cabinet_x_m if ov.cabinet_x_m is not None else cfg.drawer_task.cabinet_x_m
    cab_y = ov.cabinet_y_m if ov.cabinet_y_m is not None else cfg.drawer_task.cabinet_y_m

    wall_back_x = cab_x + 0.30
    spec.worldbody.add_geom(
        name="room_back_wall",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[wall_back_x, 0.0, 0.60],
        size=[0.04, 2.4, 0.60],
        material="room_wall_mat",
        contype=BIT_ENV,
        conaffinity=BIT_ROBOT_WHEEL | BIT_ROBOT_BODY | BIT_ROBOT_GRIPPER,
        group=2,
    )
    spec.worldbody.add_geom(
        name="room_skirting",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[wall_back_x - 0.045, 0.0, 0.045],
        size=[0.008, 2.4, 0.045],
        material="room_skirting_mat",
        contype=0,
        conaffinity=0,
        mass=0.0,
        group=2,
    )

    # 2. Attach heavy cabinet_drawer rotated 180 deg around Z so drawer opens toward -X (robot)
    cab_path = Path(cabinet_xml) if cabinet_xml is not None else DEFAULT_CABINET_XML
    cab_spec = mujoco.MjSpec.from_file(str(cab_path))

    # Update collision bitmasks on cabinet & drawer to BIT_ENV
    for g in cab_spec.geoms:
        if g.contype != 0 or g.conaffinity != 0:
            g.contype = BIT_ENV
            g.conaffinity = (
                BIT_FLOOR | BIT_ENV | BIT_ROBOT_WHEEL | BIT_ROBOT_BODY | BIT_ROBOT_GRIPPER
            )

    # Configure drawer slide physics from config / overrides
    slide_jnt = cab_spec.joint("drawer_slide")
    fric = (
        ov.drawer_frictionloss_n
        if ov.drawer_frictionloss_n is not None
        else cfg.drawer_task.drawer_frictionloss_n
    )
    damp = (
        ov.drawer_damping_ns_per_m
        if ov.drawer_damping_ns_per_m is not None
        else cfg.drawer_task.drawer_damping_ns_per_m
    )
    slide_jnt.frictionloss = float(fric)
    slide_jnt.damping[0] = float(damp)
    slide_jnt.range = [0.0, float(cfg.drawer_task.drawer_max_open_m)]

    # Scale drawer mass to match config & domain randomization
    drawer_body = cab_spec.body("drawer")
    base_drawer_mass = sum(
        float(g.mass) for g in drawer_body.geoms if g.mass is not None and g.mass > 0
    )
    target_drawer_mass = cfg.drawer_task.drawer_mass_kg * ov.drawer_mass_scale
    if base_drawer_mass > 0.0:
        scale = target_drawer_mass / base_drawer_mass
        for g in drawer_body.geoms:
            if g.mass is not None and g.mass > 0:
                g.mass = float(g.mass) * scale

    cab_frame = spec.worldbody.add_frame(
        pos=[cab_x, cab_y, 0.0],
        quat=[0.0, 0.0, 0.0, 1.0],  # 180 deg around Z: cabinet +X faces world -X (toward robot)
    )
    spec.attach(cab_spec, frame=cab_frame, prefix="cab_")

    # 3. Declarative contact sensors (fixed-size deterministic observations for WBC & RL)
    # Fixed-jaw <-> drawer and moving-jaw <-> drawer net contact forces
    # intprm = [data_bitmask=(1<<FOUND)|(1<<FORCE)=3, reduce=3 (netforce), num=1] -> dim 4
    s_fix = spec.add_sensor(
        name="fixed_jaw_drawer_contact",
        type=mujoco.mjtSensor.mjSENS_CONTACT,
        objtype=mujoco.mjtObj.mjOBJ_BODY,
        objname="arm_gripper_link",
        reftype=mujoco.mjtObj.mjOBJ_BODY,
        refname="cab_drawer",
    )
    s_fix.intprm[0] = (1 << int(mujoco.mjtConDataField.mjCONDATA_FOUND)) | (
        1 << int(mujoco.mjtConDataField.mjCONDATA_FORCE)
    )
    s_fix.intprm[1] = 3  # reduce = netforce
    s_fix.intprm[2] = 1  # num = 1

    s_mov = spec.add_sensor(
        name="moving_jaw_drawer_contact",
        type=mujoco.mjtSensor.mjSENS_CONTACT,
        objtype=mujoco.mjtObj.mjOBJ_BODY,
        objname="arm_moving_jaw_so101_v1_link",
        reftype=mujoco.mjtObj.mjOBJ_BODY,
        refname="cab_drawer",
    )
    s_mov.intprm[0] = (1 << int(mujoco.mjtConDataField.mjCONDATA_FOUND)) | (
        1 << int(mujoco.mjtConDataField.mjCONDATA_FORCE)
    )
    s_mov.intprm[1] = 3  # reduce = netforce
    s_mov.intprm[2] = 1  # num = 1

    # 4. Fixed inspection & demo cameras
    spec.worldbody.add_camera(
        name="side_view",
        pos=[0.75, -1.65, 0.72],
        xyaxes=[1.0, 0.0, 0.0, 0.0, 0.12, 0.99],
        fovy=42.0,
    )
    spec.worldbody.add_camera(
        name="iso_view",
        pos=[-0.45, -1.50, 1.25],
        xyaxes=[0.76, -0.65, 0.0, 0.28, 0.32, 0.90],
        fovy=44.0,
    )
    spec.worldbody.add_camera(
        name="closeup_handle",
        pos=[1.00, -0.58, 0.66],
        xyaxes=[1.0, 0.0, 0.0, 0.0, 0.18, 0.98],
        fovy=38.0,
    )

    return spec


def build_drawer_scene_model(
    cfg: WBCConfig,
    overrides: SceneOverrides | None = None,
    robot_xml: str | Path | None = None,
    cabinet_xml: str | Path | None = None,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Compile the drawer scene MjSpec, set initial home pose, and forward kinematics."""
    spec = build_drawer_scene_spec(
        cfg=cfg,
        overrides=overrides,
        robot_xml=robot_xml,
        cabinet_xml=cabinet_xml,
    )
    model = spec.compile()
    data = mujoco.MjData(model)
    reset_scene_to_home(model, data, cfg, overrides)
    return model, data


def reset_scene_to_home(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    cfg: WBCConfig,
    overrides: SceneOverrides | None = None,
) -> None:
    """Reset robot base, arm joints, gripper, actuators, and drawer to clean initial state."""
    ov = overrides or SceneOverrides()
    mujoco.mj_resetData(model, data)

    rx = ov.robot_init_x_m if ov.robot_init_x_m is not None else cfg.drawer_task.robot_init_x_m
    ry = ov.robot_init_y_m if ov.robot_init_y_m is not None else cfg.drawer_task.robot_init_y_m
    ryaw = ov.robot_init_yaw_rad if ov.robot_init_yaw_rad is not None else cfg.drawer_task.robot_init_yaw_rad

    # Set floating base pose directly via named joint accessor
    base_jnt = data.joint("floating_base")
    base_jnt.qpos[:] = [
        rx,
        ry,
        0.05,
        math.cos(0.5 * ryaw),
        0.0,
        0.0,
        math.sin(0.5 * ryaw),
    ]

    for jname, q0 in zip(cfg.robot.arm_joints, cfg.robot.arm_home_q):
        data.joint(jname).qpos = float(q0)
        data.actuator(f"{jname}_position").ctrl = float(q0)

    data.joint(cfg.robot.gripper_joint).qpos = float(cfg.robot.gripper_open_q)
    data.actuator(f"{cfg.robot.gripper_joint}_position").ctrl = float(cfg.robot.gripper_open_q)
    data.actuator("left_wheel_velocity").ctrl = 0.0
    data.actuator("right_wheel_velocity").ctrl = 0.0
    data.joint("cab_drawer_slide").qpos = 0.0

    mujoco.mj_forward(model, data)
    # Brief settle so wheels seat cleanly on the floor
    for _ in range(50):
        mujoco.mj_step(model, data)
    # Zero any micro-drift on wheels/drawer from settle
    data.qvel[:] = 0.0
    data.joint("cab_drawer_slide").qpos = 0.0
    mujoco.mj_forward(model, data)
