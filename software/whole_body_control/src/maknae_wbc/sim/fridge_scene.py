"""MuJoCo scene builder and physics backend for Maknae mini-fridge door opening.

Models the real 472 x 492 x 450 mm compact mini-fridge with:
  - Top recessed pocket handle (non-prehensile / semi-prehensile finger hook)
  - Right-hand hinge (viewer's right, swings outward + right over a ~45 cm arc)
  - Realistic nonlinear magnetic rubber gasket seal:
      tau_mag(theta) = -tau_seal * exp(-max(theta, 0) / theta_decay)
    producing a sharp 15-28 N breakaway threshold near theta=0..2 deg that
    abruptly releases once the rubber gasket peels off the frame!
  - Optional free-standing rubber-foot physics vs grounded carcass
  - Declarative contact sensors for gripper-to-door and chassis-to-fridge impacts
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from maknae_wbc.config import DEFAULT_FRIDGE_XML, WBCConfig
from maknae_wbc.interfaces.ros2_backend import twist_to_wheel_radps
from maknae_wbc.interfaces.types import WholeBodyCommand, WholeBodyState
from maknae_wbc.sim.mujoco_backend import quat_to_yaw
from maknae_wbc.sim.robot_spec import (
    BIT_ENV,
    BIT_FLOOR,
    BIT_ROBOT_BODY,
    BIT_ROBOT_GRIPPER,
    BIT_ROBOT_WHEEL,
    load_maknae_robot_spec,
)

# Lever arm from door hinge to recessed pocket target site (matches mini_fridge/model.xml)
FRIDGE_HANDLE_LEVER_M = 0.370


@dataclass(frozen=True)
class FridgeSceneOverrides:
    """Physical and pose parameters randomized during RL Domain Randomization."""

    # Nonlinear magnetic gasket breakaway force at handle [N]
    magnetic_seal_force_n: float = 20.0
    # Angular decay constant of magnetic seal [rad] (~1.25 deg -> sharp realistic pop)
    magnetic_seal_decay_rad: float = 0.022
    # Hinge Coulomb dry friction [Nm] and viscous damping [Nm*s/rad]
    hinge_frictionloss_nm: float = 0.40
    hinge_damping: float = 0.45
    # Mild gravity/self-closing hinge bias torque [Nm] (simulates slight back-tilt)
    hinge_closing_bias_nm: float = 0.15
    # Robot hardware randomization
    arm_torque_scale: float = 1.0
    wheel_friction: float = 1.35
    # Fridge & robot placement
    fridge_x_m: float = 1.30
    fridge_y_m: float = 0.00
    fridge_yaw_rad: float = math.pi  # faces world -X toward robot
    fridge_free: bool = False        # if True, adds freejoint so rubber feet interact with floor
    robot_init_x_m: float = 0.56     # ~52 cm in front of fridge door (post-Nav2 arrival zone)
    robot_init_y_m: float = 0.06     # slightly toward handle side (+Y in world when fridge rotated 180)
    robot_init_yaw_rad: float = 0.0
    # Control timing (25 Hz RL control = 40 ms = 20 substeps of 2 ms)
    control_dt_s: float = 0.04


def build_fridge_scene_spec(
    cfg: WBCConfig,
    overrides: FridgeSceneOverrides | None = None,
    robot_xml: str | Path | None = None,
    fridge_xml: str | Path | None = None,
) -> mujoco.MjSpec:
    """Build Maknae + mini_fridge MjSpec scene."""
    ov = overrides or FridgeSceneOverrides()
    spec = load_maknae_robot_spec(hw_cfg=cfg.robot, robot_xml=robot_xml)
    spec.modelname = "maknae_mini_fridge_scene"
    spec.compiler.degree = False
    spec.compiler.autolimits = True

    # Apply robot DR overrides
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

    base_body = spec.body("base_link")
    base_body.pos = [ov.robot_init_x_m, ov.robot_init_y_m, 0.05]
    base_body.quat = [math.cos(0.5 * ov.robot_init_yaw_rad), 0.0, 0.0, math.sin(0.5 * ov.robot_init_yaw_rad)]

    spec.option.timestep = cfg.control.sim_dt_s
    spec.option.gravity = [0.0, 0.0, -9.81]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    spec.option.iterations = 80
    spec.option.ls_iterations = 20

    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 720
    spec.visual.global_.azimuth = 138.0
    spec.visual.global_.elevation = -22.0
    spec.visual.quality.shadowsize = 4096
    # Goldilocks studio exposure: soft ambient + directional 3-point lighting gives crisp
    # edge/pocket/gasket readability on the white mini-fridge with zero glare or clipping.
    spec.visual.headlight.ambient = [0.21, 0.22, 0.24]
    spec.visual.headlight.diffuse = [0.12, 0.12, 0.13]
    spec.visual.headlight.specular = [0.03, 0.03, 0.03]

    spec.add_texture(
        name="indoor_skybox",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.30, 0.35, 0.42],
        rgb2=[0.17, 0.20, 0.26],
        width=256,
        height=256,
    )
    floor_tex = spec.add_texture(
        name="floor_checker",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        rgb1=[0.46, 0.44, 0.41],
        rgb2=[0.42, 0.40, 0.37],
        width=256,
        height=256,
    )
    floor_mat = spec.add_material(
        name="wood_floor_mat",
        texrepeat=[8.0, 8.0],
        texuniform=True,
        roughness=0.84,
        metallic=0.0,
        reflectance=0.02,
    )
    floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = floor_tex.name

    spec.add_material(name="room_wall_mat", rgba=[0.47, 0.51, 0.56, 1.0], roughness=0.92, metallic=0.0)
    spec.add_material(name="room_skirting_mat", rgba=[0.24, 0.27, 0.31, 1.0], roughness=0.78, metallic=0.0)

    # Balanced directional studio lighting (uniform across scene, zero white blowout)
    spec.worldbody.add_light(
        name="sun_key",
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
        pos=[0.15, -2.5, 2.7],
        dir=[0.35, 0.58, -0.73],
        ambient=[0.04, 0.04, 0.05],
        diffuse=[0.52, 0.50, 0.47],
        specular=[0.11, 0.11, 0.11],
        castshadow=True,
    )
    spec.worldbody.add_light(
        name="fill_light",
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
        pos=[-1.8, 2.1, 2.0],
        dir=[-0.50, -0.50, -0.70],
        diffuse=[0.22, 0.25, 0.30],
        specular=[0.04, 0.04, 0.05],
        castshadow=False,
    )
    spec.worldbody.add_light(
        name="rim_light",
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
        pos=[2.3, 1.4, 2.0],
        dir=[-0.65, 0.45, -0.61],
        diffuse=[0.12, 0.13, 0.15],
        specular=[0.05, 0.05, 0.05],
        castshadow=False,
    )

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

    wall_back_x = ov.fridge_x_m + 0.28
    spec.worldbody.add_geom(
        name="room_back_wall",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[wall_back_x, 0.0, 0.60],
        size=[0.04, 2.4, 0.60],
        material="room_wall_mat",
        contype=BIT_ENV,
        conaffinity=BIT_ROBOT_WHEEL | BIT_ROBOT_BODY | BIT_ROBOT_GRIPPER | BIT_ENV,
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

    # Attach audited mini_fridge rotated by fridge_yaw_rad (default pi -> door faces -X toward robot)
    f_path = Path(fridge_xml) if fridge_xml is not None else DEFAULT_FRIDGE_XML
    f_spec = mujoco.MjSpec.from_file(str(f_path))
    if ov.fridge_free:
        f_spec.worldbody.first_body().add_freejoint(name="carcass_free")

    for g in f_spec.geoms:
        if g.contype != 0 or g.conaffinity != 0:
            g.contype = BIT_ENV
            g.conaffinity = BIT_FLOOR | BIT_ENV | BIT_ROBOT_WHEEL | BIT_ROBOT_BODY | BIT_ROBOT_GRIPPER

    hinge = f_spec.joint("door_hinge")
    hinge.frictionloss = float(ov.hinge_frictionloss_nm)
    hinge.damping[0] = float(ov.hinge_damping)

    f_frame = spec.worldbody.add_frame(
        pos=[ov.fridge_x_m, ov.fridge_y_m, 0.0],
        quat=[math.cos(0.5 * ov.fridge_yaw_rad), 0.0, 0.0, math.sin(0.5 * ov.fridge_yaw_rad)],
    )
    spec.attach(f_spec, frame=f_frame, prefix="fridge_")

    # Declarative contact sensors (fixed-size deterministic vectors for RL & diagnostics)
    bitmask = (1 << int(mujoco.mjtConDataField.mjCONDATA_FOUND)) | (
        1 << int(mujoco.mjtConDataField.mjCONDATA_FORCE)
    )
    for sname, b1, b2 in (
        ("fixed_jaw_door_contact", "arm_gripper_link", "fridge_fridge_door"),
        ("moving_jaw_door_contact", "arm_moving_jaw_so101_v1_link", "fridge_fridge_door"),
        ("chassis_fridge_contact", "base_link", "fridge_mini_fridge"),
        ("chassis_door_contact", "base_link", "fridge_fridge_door"),
    ):
        s = spec.add_sensor(
            name=sname,
            type=mujoco.mjtSensor.mjSENS_CONTACT,
            objtype=mujoco.mjtObj.mjOBJ_BODY,
            objname=b1,
            reftype=mujoco.mjtObj.mjOBJ_BODY,
            refname=b2,
        )
        s.intprm[0] = bitmask
        s.intprm[1] = 3  # reduce = netforce
        s.intprm[2] = 1  # num = 1 -> [found, fx, fy, fz]

    # Inspection & training evaluation cameras
    spec.worldbody.add_camera(
        name="iso_view",
        pos=[-0.30, -1.35, 1.15],
        xyaxes=[0.74, -0.67, 0.0, 0.28, 0.31, 0.91],
        fovy=44.0,
    )
    spec.worldbody.add_camera(
        name="side_view",
        pos=[0.80, -1.45, 0.65],
        xyaxes=[1.0, 0.0, 0.0, 0.0, 0.14, 0.99],
        fovy=42.0,
    )
    spec.worldbody.add_camera(
        name="top_view",
        pos=[0.85, -0.05, 2.05],
        xyaxes=[0.0, 1.0, 0.0, -1.0, 0.0, 0.0],
        fovy=46.0,
    )
    spec.worldbody.add_camera(
        name="pocket_closeup",
        pos=[0.78, 0.55, 0.72],
        xyaxes=[-0.72, -0.69, 0.0, 0.34, -0.35, 0.87],
        fovy=38.0,
    )

    return spec


class MuJoCoFridgeBackend:
    """MuJoCo backend for Maknae mini-fridge task with nonlinear magnetic gasket."""

    def __init__(
        self,
        cfg: WBCConfig,
        overrides: FridgeSceneOverrides | None = None,
        robot_xml: str | Path | None = None,
        fridge_xml: str | Path | None = None,
    ) -> None:
        self.cfg = cfg
        self.overrides = overrides or FridgeSceneOverrides()
        self.robot_xml = robot_xml
        self.fridge_xml = fridge_xml
        self.model = build_fridge_scene_spec(
            cfg=cfg,
            overrides=self.overrides,
            robot_xml=robot_xml,
            fridge_xml=fridge_xml,
        ).compile()
        self.data = mujoco.MjData(self.model)
        self._hinge_dof = int(self.model.joint("fridge_door_hinge").dofadr[0])
        self._last_mag_torque_nm = 0.0
        self.reset(rebuild=False)

    @property
    def n_substeps(self) -> int:
        return max(1, int(round(self.overrides.control_dt_s / self.cfg.control.sim_dt_s)))

    def compute_magnetic_gasket_torque_nm(self, door_angle_rad: float) -> float:
        """Nonlinear magnetic seal + mild self-closing torque on door_hinge [Nm].

        Negative torque pulls the door closed (toward theta = 0).
        """
        ov = self.overrides
        theta = max(0.0, float(door_angle_rad))
        tau_seal = ov.magnetic_seal_force_n * FRIDGE_HANDLE_LEVER_M
        tau_mag = -tau_seal * math.exp(-theta / max(1e-4, ov.magnetic_seal_decay_rad))
        # Mild self-closing bias when partially open
        tau_bias = -ov.hinge_closing_bias_nm if theta > 0.002 else 0.0
        return float(tau_mag + tau_bias)

    def reset(
        self,
        overrides: FridgeSceneOverrides | None = None,
        rebuild: bool = False,
        init_arm_q: np.ndarray | None = None,
        init_gripper_q: float | None = None,
    ) -> WholeBodyState:
        if overrides is not None:
            # Fast in-place parameter update when only friction/seal/poses changed
            need_rebuild = rebuild or (overrides.fridge_free != self.overrides.fridge_free) or (
                abs(overrides.fridge_x_m - self.overrides.fridge_x_m) > 1e-6
                or abs(overrides.fridge_y_m - self.overrides.fridge_y_m) > 1e-6
                or abs(overrides.fridge_yaw_rad - self.overrides.fridge_yaw_rad) > 1e-6
            )
            self.overrides = overrides
            if need_rebuild:
                self.model = build_fridge_scene_spec(
                    cfg=self.cfg,
                    overrides=self.overrides,
                    robot_xml=self.robot_xml,
                    fridge_xml=self.fridge_xml,
                ).compile()
                self.data = mujoco.MjData(self.model)
                self._hinge_dof = int(self.model.joint("fridge_door_hinge").dofadr[0])
            else:
                # Mutate compiled model fields directly (zero-compile DR!)
                self.model.joint("fridge_door_hinge").frictionloss = float(overrides.hinge_frictionloss_nm)
                self.model.dof_damping[self._hinge_dof] = float(overrides.hinge_damping)
                for wname in ("left_wheel_link_collision_0", "right_wheel_link_collision_0"):
                    self.model.geom(wname).friction[0] = float(overrides.wheel_friction)
                for jname, base_lim in zip(self.cfg.robot.arm_joints, self.cfg.robot.arm_torque_limit_nm):
                    lim = float(base_lim) * float(overrides.arm_torque_scale)
                    self.model.actuator(f"{jname}_position").forcerange[:] = [-lim, lim]

        mujoco.mj_resetData(self.model, self.data)
        ov = self.overrides
        hw = self.cfg.robot

        self.data.joint("floating_base").qpos[:] = [
            ov.robot_init_x_m,
            ov.robot_init_y_m,
            0.05,
            math.cos(0.5 * ov.robot_init_yaw_rad),
            0.0,
            0.0,
            math.sin(0.5 * ov.robot_init_yaw_rad),
        ]
        q_arm0 = (
            np.asarray(init_arm_q, dtype=np.float64)
            if init_arm_q is not None
            else np.array([0.0, 0.35, -0.35, 0.55, 0.0], dtype=np.float64)
        )
        for jname, q0 in zip(hw.arm_joints, q_arm0):
            self.data.joint(jname).qpos = float(q0)
            self.data.actuator(f"{jname}_position").ctrl = float(q0)

        g0 = float(init_gripper_q) if init_gripper_q is not None else 0.10
        self.data.joint(hw.gripper_joint).qpos = g0
        self.data.actuator(f"{hw.gripper_joint}_position").ctrl = g0
        self.data.actuator("left_wheel_velocity").ctrl = 0.0
        self.data.actuator("right_wheel_velocity").ctrl = 0.0
        self.data.joint("fridge_door_hinge").qpos = 0.0
        mujoco.mj_forward(self.model, self.data)

        # Brief settle on wheels with gasket closed
        for _ in range(40):
            self._step_physics_once()
        self.data.qvel[:] = 0.0
        self.data.joint("fridge_door_hinge").qpos = 0.0
        mujoco.mj_forward(self.model, self.data)
        return self.get_state()

    def _step_physics_once(self) -> None:
        mujoco.mj_step1(self.model, self.data)
        theta = float(self.data.joint("fridge_door_hinge").qpos[0])
        tau_mag = self.compute_magnetic_gasket_torque_nm(theta)
        self._last_mag_torque_nm = tau_mag
        self.data.qfrc_applied[:] = 0.0
        self.data.qfrc_applied[self._hinge_dof] = tau_mag
        mujoco.mj_step2(self.model, self.data)

    def write_command_to_ctrl(self, cmd: WholeBodyCommand) -> None:
        hw = self.cfg.robot
        vx = float(np.clip(cmd.base_vx_mps, -hw.max_base_vx_mps, hw.max_base_vx_mps))
        wz = float(np.clip(cmd.base_wz_radps, -hw.max_base_wz_radps, hw.max_base_wz_radps))
        wl, wr = twist_to_wheel_radps(vx, wz, hw.wheel_radius_m, hw.wheel_separation_m, hw.max_wheel_radps)
        self.data.actuator("left_wheel_velocity").ctrl = wl
        self.data.actuator("right_wheel_velocity").ctrl = wr
        for jname, qd in zip(hw.arm_joints, cmd.arm_q_target):
            jnt = self.model.joint(jname)
            self.data.actuator(f"{jname}_position").ctrl = float(np.clip(qd, float(jnt.range[0]), float(jnt.range[1])))
        gjnt = self.model.joint(hw.gripper_joint)
        self.data.actuator(f"{hw.gripper_joint}_position").ctrl = float(
            np.clip(cmd.gripper_q_target, float(gjnt.range[0]), float(gjnt.range[1]))
        )

    def apply_command(self, cmd: WholeBodyCommand) -> WholeBodyState:
        self.write_command_to_ctrl(cmd)
        for _ in range(self.n_substeps):
            self._step_physics_once()
        return self.get_state()

    def stop(self) -> None:
        self.write_command_to_ctrl(WholeBodyCommand.hold(self.get_state()))

    def get_door_angle_rad(self) -> float:
        return float(self.data.joint("fridge_door_hinge").qpos[0])

    def get_door_vel_radps(self) -> float:
        return float(self.data.joint("fridge_door_hinge").qvel[0])

    def get_pocket_pose_world(self) -> tuple[np.ndarray, np.ndarray]:
        site = self.data.site("fridge_door_handle_pocket_site")
        return site.xpos.copy(), site.xmat.reshape(3, 3).copy()

    def get_ee_pose(self) -> tuple[np.ndarray, np.ndarray]:
        site = self.data.site("grasp_site")
        return site.xpos.copy(), site.xmat.reshape(3, 3).copy()

    def get_chassis_impact_force_n(self) -> float:
        c1 = self.data.sensor("chassis_fridge_contact").data
        c2 = self.data.sensor("chassis_door_contact").data
        f1 = float(np.linalg.norm(c1[1:4])) if c1[0] > 0.5 else 0.0
        f2 = float(np.linalg.norm(c2[1:4])) if c2[0] > 0.5 else 0.0
        return f1 + f2

    def get_state(self) -> WholeBodyState:
        d = self.data
        hw = self.cfg.robot
        base_qpos = d.joint("floating_base").qpos
        base_qvel = d.joint("floating_base").qvel
        base_xy = base_qpos[0:2].copy()
        base_yaw = quat_to_yaw(base_qpos[3:7])
        c, s = math.cos(base_yaw), math.sin(base_yaw)
        base_vx = float(c * base_qvel[0] + s * base_qvel[1])
        base_wz = float(base_qvel[5])

        wheel_pos = np.array(
            [float(d.joint("left_wheel_joint").qpos[0]), float(d.joint("right_wheel_joint").qpos[0])],
            dtype=np.float64,
        )
        wheel_vel = np.array(
            [float(d.joint("left_wheel_joint").qvel[0]), float(d.joint("right_wheel_joint").qvel[0])],
            dtype=np.float64,
        )
        wheel_tau = np.array(
            [float(d.actuator("left_wheel_velocity").force[0]), float(d.actuator("right_wheel_velocity").force[0])],
            dtype=np.float64,
        )
        arm_q = np.array([float(d.joint(j).qpos[0]) for j in hw.arm_joints], dtype=np.float64)
        arm_dq = np.array([float(d.joint(j).qvel[0]) for j in hw.arm_joints], dtype=np.float64)
        arm_tau = np.array([float(d.actuator(f"{j}_position").force[0]) for j in hw.arm_joints], dtype=np.float64)
        grip_q = float(d.joint(hw.gripper_joint).qpos[0])
        grip_dq = float(d.joint(hw.gripper_joint).qvel[0])
        grip_tau = float(d.actuator(f"{hw.gripper_joint}_position").force[0])

        fix_c = d.sensor("fixed_jaw_door_contact").data
        mov_c = d.sensor("moving_jaw_door_contact").data
        fix_f = fix_c[1:4].copy() if fix_c[0] > 0.5 else np.zeros(3, dtype=np.float64)
        mov_f = mov_c[1:4].copy() if mov_c[0] > 0.5 else np.zeros(3, dtype=np.float64)
        return WholeBodyState(
            timestamp_s=float(d.time),
            base_pos_xy=base_xy,
            base_yaw=base_yaw,
            base_vel_vx=base_vx,
            base_vel_wz=base_wz,
            wheel_pos_rad=wheel_pos,
            wheel_vel_radps=wheel_vel,
            wheel_torque_nm=wheel_tau,
            arm_q=arm_q,
            arm_dq=arm_dq,
            arm_torque_nm=arm_tau,
            gripper_q=grip_q,
            gripper_dq=grip_dq,
            gripper_torque_nm=grip_tau,
            imu_gyro_radps=d.sensor("imu_gyro").data.copy(),
            imu_acc_mps2=d.sensor("imu_accelerometer").data.copy(),
            gripper_contact_force_n=float(np.linalg.norm(fix_f) + np.linalg.norm(mov_f)),
            gripper_contact_wrench_world=fix_f + mov_f,
        )
