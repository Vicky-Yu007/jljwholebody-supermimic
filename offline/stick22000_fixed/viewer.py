"""Interactive MuJoCo replay of the verified fixed and stick controllers."""
import argparse
import socket
import time

import mujoco as mj
import numpy as np
import viser

from handoff import cfg, m, q, tests, trial, warm


class Viewer:
    def __init__(self, port):
        self.axis = False
        self.restart = False
        # Avoid Viser silently selecting a different port and opening a stale page.
        with socket.socket() as probe:
            probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                probe.bind(("127.0.0.1", port))
            except OSError as exc:
                raise SystemExit(f"Cannot bind 127.0.0.1:{port}. Set VISER_PORT to a free port. {exc}")
        self.server = server = viser.ViserServer(host="127.0.0.1", port=port)
        if server.get_port() != port:
            server.stop()
            raise SystemExit("Port unavailable. Set VISER_PORT to a free port.")
        server.scene.add_grid("/floor", width=50, height=12, cell_size=.25)
        server.initial_camera.position = (2.6, -2.7, 1.45)
        server.initial_camera.look_at = (.3, 0, .8)
        server.gui.add_markdown(
            "**22000 步 · 减晃与航向修正 · 离线仿真**  \n"
            "先站立 5 秒，再自动切入 SuperMimic。等 ready 后点击推杆。"
            "松杆请求收步，等 ready_stopped 后再推。"
        )
        self.status = server.gui.add_markdown("等待连接")
        self.push = server.gui.add_button("推杆", disabled=True)

        @self.push.on_click
        def push(_):
            if not self.push.disabled:
                self.axis = True

        @server.gui.add_button("松杆").on_click
        def release(_):
            self.axis = False

        @server.gui.add_button("重置仿真").on_click
        def reset(_):
            self.axis = False
            self.restart = True

        self.nodes = {}
        for i in np.where((m.geom_group == 1) & (m.geom_type == mj.mjtGeom.mjGEOM_MESH))[0]:
            j = m.geom_dataid[i]
            v, f = m.mesh_vertadr[j], m.mesh_faceadr[j]
            self.nodes[i] = server.scene.add_mesh_simple(
                f"/robot/g{i}",
                vertices=m.mesh_vert[v:v + m.mesh_vertnum[j]].copy(),
                faces=m.mesh_face[f:f + m.mesh_facenum[j]].copy(),
                color=(184, 203, 222),
            )
        print(f"Viewer ready: http://127.0.0.1:{port}/ ({len(self.nodes)} meshes)")

    def draw(self, d, t, phase):
        if self.restart or not self.server.get_clients():
            self.restart = True
            return True
        if phase == "fixed":
            self.origin = d.qpos[:2].copy()
            self.drift = 0.
            self.peak_tilt = 0.
        elif t == 0:
            self.origin = d.qpos[:2].copy()
        xy = d.qpos[:2] - self.origin
        if phase != "fixed" and t <= 100:
            self.drift = max(self.drift, 100. * np.linalg.norm(xy))
            tilt = np.degrees(np.arccos(np.clip(1.-2.*sum(d.qpos[4:6]**2), -1., 1.)))
            self.peak_tilt = max(self.peak_tilt, tilt)
        disabled = phase not in ("ready", "ready_stopped")
        if self.push.disabled != disabled:
            self.push.disabled = disabled
        if t % 2 == 0:
            with self.server.atomic():
                quat = np.empty(4)
                for i, node in self.nodes.items():
                    mj.mju_mat2Quat(quat, d.geom_xmat[i])
                    node.wxyz = tuple(quat)
                    node.position = tuple(d.geom_xpos[i])
                if t % 5 == 0:
                    self.status.content = (
                        f"**{phase}** · {t / 50:.1f} s · {'推杆' if self.axis else '松杆'}"
                        + ("\n\n准备站立，等待接管" if phase == "fixed" else
                           f"\n\n接管后前进 {xy[0]:+.2f} m · 横移 {xy[1]*100:+.1f} cm"
                           f"\n\n头 2 秒峰值　位移 {self.drift:.2f} cm · 倾角 {self.peak_tilt:.2f}°")
                    )
        time.sleep(max(0, self.start + t * .02 - time.monotonic()))
        return False

    def run(self):
        while True:
            self.push.disabled = True
            self.axis = self.restart = False
            while not self.server.get_clients():
                time.sleep(.1)
            d = mj.MjData(m)
            d.qpos[:] = q
            mj.mj_forward(m, d)
            self.start = time.monotonic()
            seconds = cfg["modes"]["fixed"]["transition_duration_s"]
            elapsed, angle = warm(d, seconds, self)
            if self.restart:
                continue
            if elapsed == seconds and angle < cfg["loop"]["max_tilt_deg"]:
                self.start = time.monotonic()
                self.axis = False
                trial(
                    tests[0], self, initial=d,
                    peak=cfg["danc"]["stick_pitch_peak_rad"],
                    duration=cfg["danc"]["takeover_duration_s"],
                )
            if not self.restart:
                self.push.disabled = True
                self.axis = False
                self.status.content = "仿真提前结束，请重置"
                while self.server.get_clients() and not self.restart:
                    time.sleep(.1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=18096)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("VISER_PORT must be between 1 and 65535")
    Viewer(args.port).run()
