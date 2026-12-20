"""Simulation-side MuJoCo Studio plugin supporting BOTH Mini-Fridge and Heavy Drawer."""
from __future__ import annotations

import math
from pathlib import Path

import messages as user_messages
import mujoco
import numpy as np
from mujoco.studio import messages, plugin

from maknae_wbc.config import (
    DEFAULT_CABINET_XML,
    DEFAULT_CONFIG_PATH,
    DEFAULT_FRIDGE_XML,
    DEFAULT_ROBOT_XML,
    WBCConfig,
    load_config,
)
from maknae_wbc.controllers.decoupled_baseline import DecoupledBaselineController
from maknae_wbc.controllers.wbc_qp import WholeBodyQPController, WholeBodyTarget
from maknae_wbc.interfaces.ros2_backend import twist_to_wheel_radps
from maknae_wbc.interfaces.types import HandleEstimate, WholeBodyCommand, WholeBodyState
from maknae_wbc.model.kinematics import WholeBodyKinematics
from maknae_wbc.sim.fridge_scene import (
    FRIDGE_HANDLE_LEVER_M,
    FridgeSceneOverrides,
    build_fridge_scene_spec,
)
from maknae_wbc.sim.mujoco_backend import quat_to_yaw
from maknae_wbc.sim.scene_builder import (
    SceneOverrides,
    build_drawer_scene_spec,
    reset_scene_to_home,
)
from maknae_wbc.tasks.drawer_opening import DrawerOpeningSkill, DrawerPhase


class SimPlugin(plugin.SimPlugin):
    """Runs Maknae Whole-Body Control on either Mini-Fridge or Heavy Drawer live in Studio."""

    scene_kind: str = "fridge"
    controller_mode: str = "wbc"
    drawer_friction_n: float = 16.0
    fridge_seal_n: float = 22.0
    target_open_m: float = 0.28
    robot_init_y_m: float = 0.0
    robot_init_yaw_deg: float = 0.0
    auto_run: bool = True

    _cfg: WBCConfig | None = None
    _kin: WholeBodyKinematics | None = None
    _controller: WholeBodyQPController | DecoupledBaselineController | None = None
    _skill: DrawerOpeningSkill | None = None
    _last_ctrl_time_s: float = -1.0
    _last_cmd: WholeBodyCommand | None = None
    _peak_arm_pct: float = 0.0
    _reset_requested: bool = False
    _telem_decim: int = 0
    _fridge_step: int = 0
    _fridge_hinge_dof: int = -1

    def _drawer_overrides(self) -> SceneOverrides:
        return SceneOverrides(
            drawer_frictionloss_n=float(self.drawer_friction_n),
            robot_init_y_m=float(self.robot_init_y_m),
            robot_init_yaw_rad=math.radians(float(self.robot_init_yaw_deg)),
        )

    def _fridge_overrides(self) -> FridgeSceneOverrides:
        return FridgeSceneOverrides(
            magnetic_seal_force_n=float(self.fridge_seal_n),
            robot_init_x_m=0.52,
            robot_init_y_m=0.14 + float(self.robot_init_y_m),
            robot_init_yaw_rad=math.radians(float(self.robot_init_yaw_deg)),
        )

    def _extract_state(self, data: mujoco.MjData) -> WholeBodyState:
        assert self._cfg is not None
        hw = self._cfg.robot
        base_qpos = data.joint("floating_base").qpos
        base_qvel = data.joint("floating_base").qvel
        base_xy = base_qpos[0:2].copy()
        base_yaw = quat_to_yaw(base_qpos[3:7])
        c, s = math.cos(base_yaw), math.sin(base_yaw)
        base_vx = float(c * base_qvel[0] + s * base_qvel[1])
        base_wz = float(base_qvel[5])

        wheel_pos = np.array(
            [float(data.joint("left_wheel_joint").qpos[0]), float(data.joint("right_wheel_joint").qpos[0])],
            dtype=np.float64,
        )
        wheel_vel = np.array(
            [float(data.joint("left_wheel_joint").qvel[0]), float(data.joint("right_wheel_joint").qvel[0])],
            dtype=np.float64,
        )
        wheel_tau = np.array(
            [float(data.actuator("left_wheel_velocity").force[0]), float(data.actuator("right_wheel_velocity").force[0])],
            dtype=np.float64,
        )
        arm_q = np.array([float(data.joint(j).qpos[0]) for j in hw.arm_joints], dtype=np.float64)
        arm_dq = np.array([float(data.joint(j).qvel[0]) for j in hw.arm_joints], dtype=np.float64)
        arm_tau = np.array([float(data.actuator(f"{j}_position").force[0]) for j in hw.arm_joints], dtype=np.float64)
        grip_q = float(data.joint(hw.gripper_joint).qpos[0])
        grip_dq = float(data.joint(hw.gripper_joint).qvel[0])
        grip_tau = float(data.actuator(f"{hw.gripper_joint}_position").force[0])

        if self.scene_kind == "fridge":
            fix_c = data.sensor("fixed_jaw_door_contact").data
            mov_c = data.sensor("moving_jaw_door_contact").data
        else:
            fix_c = data.sensor("fixed_jaw_drawer_contact").data
            mov_c = data.sensor("moving_jaw_drawer_contact").data
        fix_f = fix_c[1:4].copy() if fix_c[0] > 0.5 else np.zeros(3, dtype=np.float64)
        mov_f = mov_c[1:4].copy() if mov_c[0] > 0.5 else np.zeros(3, dtype=np.float64)

        return WholeBodyState(
            timestamp_s=float(data.time),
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
            imu_gyro_radps=data.sensor("imu_gyro").data.copy(),
            imu_acc_mps2=data.sensor("imu_accelerometer").data.copy(),
            gripper_contact_force_n=float(np.linalg.norm(fix_f) + np.linalg.norm(mov_f)),
            gripper_contact_wrench_world=fix_f + mov_f,
        )

    def _apply_cmd(self, model: mujoco.MjModel, data: mujoco.MjData, cmd: WholeBodyCommand) -> None:
        assert self._cfg is not None
        hw = self._cfg.robot
        vx = float(np.clip(cmd.base_vx_mps, -hw.max_base_vx_mps, hw.max_base_vx_mps))
        wz = float(np.clip(cmd.base_wz_radps, -hw.max_base_wz_radps, hw.max_base_wz_radps))
        wl, wr = twist_to_wheel_radps(vx, wz, hw.wheel_radius_m, hw.wheel_separation_m, hw.max_wheel_radps)
        data.actuator("left_wheel_velocity").ctrl = wl
        data.actuator("right_wheel_velocity").ctrl = wr
        for jname, qd in zip(hw.arm_joints, cmd.arm_q_target):
            jnt = model.joint(jname)
            data.actuator(f"{jname}_position").ctrl = float(np.clip(qd, float(jnt.range[0]), float(jnt.range[1])))
        gjnt = model.joint(hw.gripper_joint)
        data.actuator(f"{hw.gripper_joint}_position").ctrl = float(
            np.clip(cmd.gripper_q_target, float(gjnt.range[0]), float(gjnt.range[1]))
        )

    def _reset_fridge_data(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        assert self._cfg is not None
        ov = self._fridge_overrides()
        hw = self._cfg.robot
        mujoco.mj_resetData(model, data)
        data.joint("floating_base").qpos[:] = [
            ov.robot_init_x_m,
            ov.robot_init_y_m,
            0.05,
            math.cos(0.5 * ov.robot_init_yaw_rad),
            0.0,
            0.0,
            math.sin(0.5 * ov.robot_init_yaw_rad),
        ]
        q_init = [0.0, 0.35, -0.35, 0.55, 0.0]
        for jname, q0 in zip(hw.arm_joints, q_init):
            data.joint(jname).qpos = q0
            data.actuator(f"{jname}_position").ctrl = q0
        data.joint(hw.gripper_joint).qpos = 0.65
        data.actuator(f"{hw.gripper_joint}_position").ctrl = 0.65
        data.joint("fridge_door_hinge").qpos = 0.0
        mujoco.mj_forward(model, data)

    def _init_controller(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if self._cfg is None:
            self._cfg = load_config()
        if self._kin is None:
            self._kin = WholeBodyKinematics(self._cfg.robot)
        if self.scene_kind == "fridge":
            self._controller = WholeBodyQPController(self._cfg, self._kin)
            self._controller.dt = 0.04
            self._skill = None
            self._fridge_step = 0
            self._fridge_hinge_dof = int(model.joint("fridge_door_hinge").dofadr[0])
            state = self._extract_state(data)
            self._controller.reset(state)
        else:
            if self.controller_mode == "decoupled":
                self._controller = DecoupledBaselineController(self._cfg, self._kin)
            else:
                self._controller = WholeBodyQPController(self._cfg, self._kin)
            self._skill = DrawerOpeningSkill(
                self._cfg, self._kin, self._controller, target_open_m=float(self.target_open_m)
            )
            state = self._extract_state(data)
            self._skill.reset(state)
            self._fridge_hinge_dof = -1
        self._last_ctrl_time_s = -1.0
        self._last_cmd = WholeBodyCommand.hold(self._extract_state(data))
        self._peak_arm_pct = 0.0

    @messages.handler
    def on_load_model(self, event: messages.LoadModelEvent) -> bool:
        if event.path:
            return False
        self._cfg = load_config()
        if self.scene_kind == "fridge":
            spec = build_fridge_scene_spec(self._cfg, overrides=self._fridge_overrides())
            watch_files = [str(Path(DEFAULT_CONFIG_PATH)), str(Path(DEFAULT_ROBOT_XML)), str(Path(DEFAULT_FRIDGE_XML))]
        else:
            spec = build_drawer_scene_spec(self._cfg, overrides=self._drawer_overrides())
            spec.visual.global_.azimuth = 135.0
            spec.visual.global_.elevation = -22.0
            watch_files = [str(Path(DEFAULT_CONFIG_PATH)), str(Path(DEFAULT_ROBOT_XML)), str(Path(DEFAULT_CABINET_XML))]
        self.handle.set_model(spec, watch=watch_files)
        return True

    @messages.handler
    def on_post_model(self, event: messages.PostModelEvent) -> None:
        if self._cfg is None:
            self._cfg = load_config()
        if self._reset_requested or float(event.data.time) < 1e-6:
            self._reset_requested = False
            if self.scene_kind == "fridge":
                self._reset_fridge_data(event.model, event.data)
            else:
                reset_scene_to_home(event.model, event.data, self._cfg, self._drawer_overrides())
        self._init_controller(event.model, event.data)
        self._publish_telemetry(event.data)

    @messages.handler
    def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self._reset_requested = True
            self.handle.reload()

    @messages.handler
    def on_config(self, snap: user_messages.WBCConfigSnapshot) -> None:
        rebuild = (
            self.scene_kind != snap.scene_kind
            or self.controller_mode != snap.controller_mode
            or abs(self.drawer_friction_n - snap.drawer_friction_n) > 1e-4
            or abs(self.fridge_seal_n - snap.fridge_seal_n) > 1e-4
            or abs(self.target_open_m - snap.target_open_m) > 1e-4
            or abs(self.robot_init_y_m - snap.robot_init_y_m) > 1e-4
            or abs(self.robot_init_yaw_deg - snap.robot_init_yaw_deg) > 1e-3
        )
        self.scene_kind = snap.scene_kind
        self.controller_mode = snap.controller_mode
        self.drawer_friction_n = snap.drawer_friction_n
        self.fridge_seal_n = snap.fridge_seal_n
        self.target_open_m = snap.target_open_m
        self.robot_init_y_m = snap.robot_init_y_m
        self.robot_init_yaw_deg = snap.robot_init_yaw_deg
        self.auto_run = snap.auto_run
        if rebuild:
            self._reset_requested = True
            self.handle.reload()

    @messages.handler
    def on_reset_episode(self, event: user_messages.ResetEpisodeEvent) -> None:
        del event
        self._reset_requested = True
        self.handle.reload()

    def _step_fridge_wbc_demo(self, data: mujoco.MjData, state: WholeBodyState) -> WholeBodyCommand:
        assert isinstance(self._controller, WholeBodyQPController)
        site = data.site("fridge_door_handle_pocket_site")
        pocket_p = site.xpos.copy()
        out_dir = site.xmat.reshape(3, 3)[:, 0].copy()
        out_dir /= max(1e-9, float(np.linalg.norm(out_dir)))
        lip_p = pocket_p + 0.018 * out_dir
        theta = float(data.joint("fridge_door_hinge").qpos[0])

        pitch = math.radians(78.0)
        cp, sp = math.cos(pitch), math.sin(pitch)
        rot_pinch = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)

        s = self._fridge_step
        self._fridge_step += 1
        if s < 30:
            tgt_p, tgt_r, grip, mode, bias, lock = lip_p + np.array([0, 0, 0.075]), rot_pinch, 0.85, "FREE_SPACE", 0.0, False
        elif s < 55:
            tgt_p, tgt_r, grip, mode, bias, lock = lip_p + np.array([0, 0, 0.008]), rot_pinch, 0.85, "FREE_SPACE", 0.0, False
        elif s < 75:
            tgt_p, tgt_r, grip, mode, bias, lock = lip_p + np.array([0, 0, 0.006]), rot_pinch, -0.14, "FREE_SPACE", 0.0, True
        elif theta < math.radians(88.0):
            cy, sy = math.cos(theta), math.sin(theta)
            rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
            tgt_p = lip_p + 0.09 * out_dir + np.array([0, 0, 0.006])
            tgt_r, grip, mode, bias, lock = rz @ rot_pinch, -0.14, "HEAVY_PULL", -0.22, False
        else:
            return WholeBodyCommand(0.0, 0.0, state.arm_q.copy(), 0.85)

        return self._controller.compute(
            state,
            WholeBodyTarget(
                ee_pos_world=tgt_p,
                ee_rot_world=tgt_r,
                gripper_q_target=grip,
                posture_q_ref=state.arm_q,
                mode=mode,
                pull_dir_world=out_dir,
                lock_base=lock,
                base_vx_bias=bias,
            ),
        )

    @messages.handler
    def on_pre_step(self, event: messages.PreStepEvent) -> None:
        if self._cfg is None or self._controller is None:
            self._init_controller(event.model, event.data)
        assert self._cfg is not None

        # Always apply nonlinear magnetic rubber gasket torque in mini-fridge scene
        if self.scene_kind == "fridge" and self._fridge_hinge_dof >= 0:
            theta = max(0.0, float(event.data.joint("fridge_door_hinge").qpos[0]))
            tau_seal = float(self.fridge_seal_n) * FRIDGE_HANDLE_LEVER_M
            tau_mag = -tau_seal * math.exp(-theta / 0.022) - (0.15 if theta > 0.002 else 0.0)
            event.data.qfrc_applied[:] = 0.0
            event.data.qfrc_applied[self._fridge_hinge_dof] = tau_mag

        if not self.auto_run:
            return

        t_now = float(event.data.time)
        dt = 0.04 if self.scene_kind == "fridge" else self._cfg.control.control_dt_s
        if self._last_ctrl_time_s < 0.0 or (t_now - self._last_ctrl_time_s) >= dt - 1e-6:
            state = self._extract_state(event.data)
            if self.scene_kind == "fridge":
                self._last_cmd = self._step_fridge_wbc_demo(event.data, state)
            else:
                assert self._skill is not None
                site = event.data.site("cab_drawer_handle_grasp_site")
                rot = site.xmat.reshape(3, 3)
                p = rot[:, 0].copy()
                p /= max(1e-9, float(np.linalg.norm(p)))
                b = rot[:, 1].copy()
                b /= max(1e-9, float(np.linalg.norm(b)))
                handle = HandleEstimate(
                    pos_world=site.xpos.copy(),
                    pull_dir_world=p,
                    bar_axis_world=b,
                    drawer_open_m=float(event.data.joint("cab_drawer_slide").qpos[0]),
                )
                self._last_cmd = self._skill.step(state, handle, dt_s=dt)
            self._last_ctrl_time_s = t_now
            tau_lim = self._cfg.robot.arm_torque_limit_array()
            pct = float(100.0 * np.max(np.abs(state.arm_torque_nm) / np.maximum(tau_lim, 1e-6)))
            self._peak_arm_pct = max(self._peak_arm_pct, pct)

        if self._last_cmd is not None:
            self._apply_cmd(event.model, event.data, self._last_cmd)

    def _publish_telemetry(self, data: mujoco.MjData) -> None:
        if self._cfg is None:
            return
        state = self._extract_state(data)
        tau_lim = self._cfg.robot.arm_torque_limit_array()
        arm_pcts = tuple(float(100.0 * abs(t) / max(l, 1e-6)) for t, l in zip(state.arm_torque_nm, tau_lim))
        if self.scene_kind == "fridge":
            deg = math.degrees(float(data.joint("fridge_door_hinge").qpos[0]))
            phase = "OPENED" if deg >= 82.0 else ("PULL_ARC" if self._fridge_step >= 75 else "HOOK_LIP")
            snap = user_messages.WBCTelemetrySnapshot(
                sim_time_s=float(data.time),
                scene_kind="fridge",
                controller_mode="wbc_demo",
                phase=phase,
                progress_val=deg,
                progress_target=82.0,
                progress_unit="deg",
                base_vx_mps=float(state.base_vel_vx),
                base_wz_radps=float(state.base_vel_wz),
                arm_torque_pct=(arm_pcts[0], arm_pcts[1], arm_pcts[2], arm_pcts[3], arm_pcts[4]),
                peak_arm_torque_pct=float(self._peak_arm_pct),
                wheel_torque_nm=(float(state.wheel_torque_nm[0]), float(state.wheel_torque_nm[1])),
                contact_force_n=float(state.gripper_contact_force_n),
                success=deg >= 82.0,
                failure_reason="",
            )
        else:
            assert self._skill is not None
            open_m = float(data.joint("cab_drawer_slide").qpos[0])
            success = (self._skill.phase == DrawerPhase.DONE) and (open_m >= self.target_open_m - 0.005)
            snap = user_messages.WBCTelemetrySnapshot(
                sim_time_s=float(data.time),
                scene_kind="drawer",
                controller_mode=self.controller_mode,
                phase=self._skill.phase.value,
                progress_val=open_m,
                progress_target=float(self.target_open_m),
                progress_unit="m",
                base_vx_mps=float(state.base_vel_vx),
                base_wz_radps=float(state.base_vel_wz),
                arm_torque_pct=(arm_pcts[0], arm_pcts[1], arm_pcts[2], arm_pcts[3], arm_pcts[4]),
                peak_arm_torque_pct=float(self._peak_arm_pct),
                wheel_torque_nm=(float(state.wheel_torque_nm[0]), float(state.wheel_torque_nm[1])),
                contact_force_n=float(state.gripper_contact_force_n),
                success=success,
                failure_reason=self._skill.failure_reason,
            )
        self.handle.send_to_viewer(snap)

    @messages.handler
    def on_post_step(self, event: messages.PostStepEvent) -> None:
        self._telem_decim += 1
        if self._telem_decim >= 20:
            self._telem_decim = 0
            self._publish_telemetry(event.data)
