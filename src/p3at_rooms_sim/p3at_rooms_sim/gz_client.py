"""Serviços do Gazebo (create/remove/set_pose/control) pela CLI ``gz service``.

Usar a CLI evita depender das pontes de serviço do ros_gz e funciona com a
instalação do Harmonic dos vendor packages do Jazzy (``gz`` no PATH após
``source /opt/ros/jazzy/setup.bash``).
"""
from __future__ import annotations

import math
import shutil
import subprocess


class GzError(RuntimeError):
    pass


class GzWorld:
    def __init__(self, world: str, timeout_ms: int = 5000, gz_bin: str = "gz"):
        self.world = world
        self.timeout_ms = timeout_ms
        self.gz = shutil.which(gz_bin) or gz_bin

    # ------------------------------------------------------------------ base
    def _call(self, service: str, reqtype: str, reptype: str, req: str) -> str:
        cmd = [self.gz, "service", "-s", f"/world/{self.world}/{service}",
               "--reqtype", reqtype, "--reptype", reptype,
               "--timeout", str(self.timeout_ms), "--req", req]
        try:
            out = subprocess.run(cmd, capture_output=True, text=True,
                                 timeout=self.timeout_ms / 1000.0 + 5)
        except subprocess.TimeoutExpired as e:
            raise GzError(f"timeout em {service}") from e
        txt = (out.stdout or "") + (out.stderr or "")
        if out.returncode != 0 or "data: true" not in txt:
            raise GzError(f"{service} falhou: {txt.strip()[:300]}")
        return txt

    def ready(self) -> bool:
        try:
            out = subprocess.run([self.gz, "service", "-l"], capture_output=True, text=True, timeout=10)
        except (subprocess.TimeoutExpired, FileNotFoundError):
            return False
        return f"/world/{self.world}/create" in out.stdout

    # --------------------------------------------------------------- comandos
    def spawn_file(self, sdf_path: str, name: str) -> None:
        self._call("create", "gz.msgs.EntityFactory", "gz.msgs.Boolean",
                   f'sdf_filename: "{sdf_path}" name: "{name}" allow_renaming: false')

    def remove_model(self, name: str) -> None:
        self._call("remove", "gz.msgs.Entity", "gz.msgs.Boolean",
                   f'name: "{name}" type: MODEL')

    def set_pose(self, name: str, x: float, y: float, z: float, yaw: float) -> None:
        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        self._call("set_pose", "gz.msgs.Pose", "gz.msgs.Boolean",
                   f'name: "{name}" position {{x: {x:.4f} y: {y:.4f} z: {z:.4f}}} '
                   f'orientation {{x: 0 y: 0 z: {qz:.6f} w: {qw:.6f}}}')

    def pause(self, paused: bool) -> None:
        self._call("control", "gz.msgs.WorldControl", "gz.msgs.Boolean",
                   f"pause: {'true' if paused else 'false'}")
