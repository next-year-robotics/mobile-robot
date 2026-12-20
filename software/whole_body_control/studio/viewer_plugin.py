"""Viewer-side Dear ImGui panel for Maknae Mini-Fridge & Heavy Drawer Studio."""
from __future__ import annotations

import messages as user_messages
from mujoco.studio import messages, plugin
from mujoco.studio.app import plugins as app_plugins

imgui = app_plugins.imgui

ARM_JOINT_LABELS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
)


class ViewerPlugin(plugin.ViewerPlugin):
    """Interactive control & telemetry panel for Mini-Fridge & Heavy Drawer scenes."""

    scene_kind: str = "fridge"
    controller_mode: str = "wbc"
    drawer_friction_n: float = 16.0
    fridge_seal_n: float = 22.0
    target_open_m: float = 0.28
    robot_init_y_m: float = 0.0
    robot_init_yaw_deg: float = 0.0
    auto_run: bool = True
    telemetry: user_messages.WBCTelemetrySnapshot = user_messages.WBCTelemetrySnapshot()
    window_open: bool = True

    @messages.handler
    def on_telemetry(self, snap: user_messages.WBCTelemetrySnapshot) -> None:
        self.telemetry = snap

    def _send_config(self) -> None:
        self.viewer.send_to_sim(
            user_messages.WBCConfigSnapshot(
                scene_kind=self.scene_kind,
                controller_mode=self.controller_mode,
                drawer_friction_n=self.drawer_friction_n,
                fridge_seal_n=self.fridge_seal_n,
                target_open_m=self.target_open_m,
                robot_init_y_m=self.robot_init_y_m,
                robot_init_yaw_deg=self.robot_init_yaw_deg,
                auto_run=self.auto_run,
            )
        )

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
        del event
        if not self.window_open:
            return
        expanded, self.window_open = imgui.Begin(
            "Maknae Whole-Body Control###MaknaeWBCWindow", self.window_open
        )
        try:
            if not expanded:
                return
            self.build_controls_gui()
            imgui.Separator()
            self.build_telemetry_gui()
        finally:
            imgui.End()

    def build_controls_gui(self) -> None:
        imgui.TextUnformatted("Scene")
        changed = False
        if imgui.RadioButton("Mini-Fridge (472x492x450, Magnetic Seal)##fridge", self.scene_kind == "fridge"):
            self.scene_kind = "fridge"
            changed = True
        if imgui.RadioButton("Heavy Drawer (WBC vs Decoupled)##drawer", self.scene_kind == "drawer"):
            self.scene_kind = "drawer"
            changed = True

        imgui.Separator()
        if self.scene_kind == "fridge":
            s_chg, self.fridge_seal_n = imgui.SliderFloat(
                "Magnetic Gasket Seal (N)##seal", self.fridge_seal_n, 4.0, 28.0
            )
            changed = changed or s_chg
        else:
            if imgui.RadioButton("Whole-Body QP (Base + Arm)##wbc", self.controller_mode == "wbc"):
                self.controller_mode = "wbc"
                changed = True
            if imgui.RadioButton("Decoupled Baseline (Park -> Arm)##dec", self.controller_mode == "decoupled"):
                self.controller_mode = "decoupled"
                changed = True
            f_chg, self.drawer_friction_n = imgui.SliderFloat(
                "Drawer Friction (N)##fric", self.drawer_friction_n, 4.0, 26.0
            )
            o_chg, self.target_open_m = imgui.SliderFloat(
                "Target Open (m)##open", self.target_open_m, 0.12, 0.32
            )
            changed = changed or f_chg or o_chg

        y_chg, self.robot_init_y_m = imgui.SliderFloat(
            "Start Y Offset (m)##yoff", self.robot_init_y_m, -0.16, 0.16
        )
        yaw_chg, self.robot_init_yaw_deg = imgui.SliderFloat(
            "Start Yaw (deg)##yaw", self.robot_init_yaw_deg, -12.0, 12.0
        )
        run_chg, self.auto_run = imgui.Checkbox("Auto-Run Controller##autorun", self.auto_run)

        if changed or y_chg or yaw_chg or run_chg:
            self._send_config()

        if imgui.Button("Reset & Run Episode##reset"):
            self.viewer.send_to_sim(user_messages.ResetEpisodeEvent())

    def build_telemetry_gui(self) -> None:
        t = self.telemetry
        status = "PASS" if t.success else (f"FAIL: {t.failure_reason}" if t.failure_reason else t.phase)
        imgui.TextUnformatted(f"Phase:  {status}  ({t.scene_kind})")
        imgui.TextUnformatted(f"Time:   {t.sim_time_s:5.2f} s   Mode: {t.controller_mode}")

        prog = min(1.0, max(0.0, t.progress_val / max(t.progress_target, 1e-4)))
        imgui.TextUnformatted(
            f"Open:   {t.progress_val:.2f} / {t.progress_target:.2f} {t.progress_unit} ({100.0 * prog:4.1f}%)"
        )
        imgui.TextUnformatted(f"Base:   vx = {t.base_vx_mps:+.3f} m/s   wz = {t.base_wz_radps:+.3f} rad/s")
        imgui.TextUnformatted(
            f"Wheels: L={t.wheel_torque_nm[0]:+.2f} Nm  R={t.wheel_torque_nm[1]:+.2f} Nm"
        )
        imgui.TextUnformatted(
            f"Jaw F:  {t.contact_force_n:5.1f} N   Peak Arm Load: {t.peak_arm_torque_pct:5.1f}%"
        )

        imgui.Separator()
        imgui.TextUnformatted("SO-101 Joint Load (% of STS3215 limit)")
        for name, pct in zip(ARM_JOINT_LABELS, t.arm_torque_pct):
            imgui.TextUnformatted(f"  {name:14s}: {pct:5.1f}%")
