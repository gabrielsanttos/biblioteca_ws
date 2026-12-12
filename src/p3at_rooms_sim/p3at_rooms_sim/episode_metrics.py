"""Métricas de episódio (sem ROS): sucesso, colisões, tempo, salas e trajetória.

Métricas padrão do artigo (Tabela 3): Success (%), Collision (%), Avg Time (s),
Final Dist (m). Acrescentadas para o circuito modular: sala alcançada, salas
concluídas, vãos/portas atravessados, comprimento de trajetória e erro de formação.
"""
from __future__ import annotations

import csv
import json
import math
import os
from dataclasses import asdict, dataclass, field
from typing import List, Optional, Tuple

from .room_generator import Layout

Pose2D = Tuple[float, float, float]


@dataclass
class MetricParams:
    goal_tolerance: float = 0.5
    max_episode_time: float = 180.0
    terminate_on_collision: bool = True
    collision_margin: float = 0.02         # folga da pegada do robô até a parede [m]
    robot_length: float = 0.508
    robot_width: float = 0.497
    pair_collision_distance: float = 0.55  # centro-a-centro líder/seguidor
    d_des: float = 0.90
    d_safe: float = 0.65                   # penalidade de segurança do seguidor (artigo)
    check_follower_collision: bool = True


@dataclass
class EpisodeResult:
    episode: int
    seed: int
    num_salas: int
    phase: int
    strength: float
    success: bool = False
    collision: bool = False
    collision_events: int = 0
    collision_with: str = ""
    collision_robot: str = ""
    termination: str = ""
    time: float = 0.0
    room_reached: int = 1                  # 1..num_salas (sala mais avançada em que o líder entrou)
    rooms_completed: int = 0               # portas de saída atravessadas
    gaps_passed: int = 0
    final_dist: float = float("nan")
    leader_path: float = 0.0
    follower_path: float = 0.0
    formation_error_mean: float = 0.0
    formation_error_max: float = 0.0
    dsafe_violation_time: float = 0.0
    min_clearance: float = float("inf")


class EpisodeTracker:
    FIELDS = ["t", "leader_x", "leader_y", "leader_yaw", "follower_x", "follower_y", "follower_yaw",
              "leader_v_cmd", "leader_w_cmd", "follower_v_cmd", "follower_w_cmd",
              "room", "dpair", "dist_goal", "clearance"]

    def __init__(self, layout: Layout, episode: int, params: MetricParams):
        self.lay = layout
        self.p = params
        d = layout.difficulty
        self.res = EpisodeResult(episode, layout.seed, layout.num_salas, d.phase, d.strength)
        self.t0: Optional[float] = None
        self.last: Optional[Tuple[Pose2D, Pose2D]] = None
        self.last_t: Optional[float] = None
        self.rows: List[list] = []
        self.gap_flags = [False] * layout.num_salas
        self._in_collision = False
        self._ferr_sum = 0.0
        self._ferr_n = 0
        self.done = False

    # ------------------------------------------------------------------
    def step(self, t: float, leader: Pose2D, follower: Pose2D,
             cmd_leader=(0.0, 0.0), cmd_follower=(0.0, 0.0)) -> Optional[str]:
        """Atualiza com as poses atuais; retorna o motivo de término ou None."""
        if self.done:
            return self.res.termination
        if self.t0 is None:
            self.t0 = t
        r = self.res
        r.time = t - self.t0
        lx, ly, lyaw = leader
        fx, fy, fyaw = follower

        if self.last is not None:
            (plx, ply, _), (pfx, pfy, _) = self.last
            r.leader_path += math.hypot(lx - plx, ly - ply)
            r.follower_path += math.hypot(fx - pfx, fy - pfy)
        dt = 0.0 if self.last_t is None else max(t - self.last_t, 0.0)
        self.last, self.last_t = (leader, follower), t

        # progresso por sala
        room = self.lay.room_index_at(lx)
        if 0 <= room < self.lay.num_salas:
            r.room_reached = max(r.room_reached, room + 1)
            rm = self.lay.rooms[room]
            if not self.gap_flags[room] and rm.in_exit_zone(ly):
                self.gap_flags[room] = True
        elif room >= self.lay.num_salas:
            r.room_reached = self.lay.num_salas
        r.rooms_completed = max(r.rooms_completed, min(max(room, 0), self.lay.num_salas))
        r.gaps_passed = sum(self.gap_flags)

        # formação
        dpair = math.hypot(lx - fx, ly - fy)
        ferr = abs(dpair - self.p.d_des)
        self._ferr_sum += ferr
        self._ferr_n += 1
        r.formation_error_mean = self._ferr_sum / self._ferr_n
        r.formation_error_max = max(r.formation_error_max, ferr)
        if dpair < self.p.d_safe:
            r.dsafe_violation_time += dt

        # distância ao objetivo e folga mínima
        gx, gy = self.lay.final_goal
        dist_goal = math.hypot(lx - gx, ly - gy)
        r.final_dist = dist_goal
        clear, _ = self.lay.clearance(lx, ly)
        r.min_clearance = min(r.min_clearance, clear)

        # colisões (pegada retangular contra paredes/obstáculos + par de robôs)
        hit, who = None, ""
        k = self.lay.footprint_collision(lx, ly, lyaw, self.p.robot_length, self.p.robot_width,
                                         self.p.collision_margin)
        if k:
            hit, who = k, "leader"
        elif self.p.check_follower_collision:
            k = self.lay.footprint_collision(fx, fy, fyaw, self.p.robot_length, self.p.robot_width,
                                             self.p.collision_margin)
            if k:
                hit, who = k, "follower"
        if hit is None and dpair < self.p.pair_collision_distance:
            hit, who = "robot_pair", "both"
        if hit and not self._in_collision:
            r.collision_events += 1
            if not r.collision:
                r.collision_with, r.collision_robot = hit, who
            r.collision = True
        self._in_collision = hit is not None

        self.rows.append([round(r.time, 3), round(lx, 4), round(ly, 4), round(lyaw, 4),
                          round(fx, 4), round(fy, 4), round(fyaw, 4),
                          round(cmd_leader[0], 4), round(cmd_leader[1], 4),
                          round(cmd_follower[0], 4), round(cmd_follower[1], 4),
                          room + 1, round(dpair, 4), round(dist_goal, 4), round(clear, 4)])

        # término
        if dist_goal <= self.p.goal_tolerance:
            return self._finish("success")
        if hit and self.p.terminate_on_collision:
            return self._finish("collision")
        if r.time >= self.p.max_episode_time:
            return self._finish("timeout")
        return None

    def abort(self, reason: str = "aborted") -> str:
        return self._finish(reason)

    def _finish(self, reason: str) -> str:
        self.done = True
        self.res.termination = reason
        self.res.success = reason == "success"
        if self.res.success:
            self.res.rooms_completed = self.lay.num_salas
        return reason

    # ---------------------------------------------------------------- saída
    def write_trajectory(self, path: str) -> None:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(self.FIELDS)
            w.writerows(self.rows)


class RunLogger:
    """Pasta do run: episodes.csv, summary.json, layouts/, trajectories/."""

    def __init__(self, run_dir: str, meta: dict):
        self.dir = run_dir
        os.makedirs(os.path.join(run_dir, "layouts"), exist_ok=True)
        os.makedirs(os.path.join(run_dir, "trajectories"), exist_ok=True)
        self.results: List[EpisodeResult] = []
        self.meta = meta
        with open(os.path.join(run_dir, "run_config.json"), "w") as f:
            json.dump(meta, f, indent=1)

    def layout_path(self, ep: int, ext: str) -> str:
        return os.path.join(self.dir, "layouts", f"ep_{ep:04d}.{ext}")

    def traj_path(self, ep: int) -> str:
        return os.path.join(self.dir, "trajectories", f"ep_{ep:04d}.csv")

    def add(self, res: EpisodeResult) -> dict:
        self.results.append(res)
        path = os.path.join(self.dir, "episodes.csv")
        row = asdict(res)
        new = not os.path.exists(path)
        with open(path, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(row.keys()))
            if new:
                w.writeheader()
            w.writerow(row)
        summ = self.summary()
        with open(os.path.join(self.dir, "summary.json"), "w") as f:
            json.dump(summ, f, indent=1)
        return summ

    def summary(self) -> dict:
        rs = self.results
        n = len(rs)
        if n == 0:
            return {"episodes": 0}
        succ = [r for r in rs if r.success]

        def mean(v):
            v = [x for x in v if x == x and x != float("inf")]
            return sum(v) / len(v) if v else float("nan")

        def std(v):
            m = mean(v)
            v = [x for x in v if x == x]
            return (sum((x - m) ** 2 for x in v) / len(v)) ** 0.5 if v else float("nan")
        hist = {}
        for r in rs:
            hist[r.room_reached] = hist.get(r.room_reached, 0) + 1
        return {
            "episodes": n,
            "success_rate": 100.0 * len(succ) / n,
            "collision_rate": 100.0 * sum(r.collision for r in rs) / n,
            "timeout_rate": 100.0 * sum(r.termination == "timeout" for r in rs) / n,
            "avg_time_success": mean([r.time for r in succ]),
            "std_time_success": std([r.time for r in succ]),
            "final_dist_mean": mean([r.final_dist for r in rs]),
            "final_dist_std": std([r.final_dist for r in rs]),
            "room_reached_mean": mean([r.room_reached for r in rs]),
            "rooms_completed_mean": mean([r.rooms_completed for r in rs]),
            "room_reached_hist": {str(k): v for k, v in sorted(hist.items())},
            "formation_error_mean": mean([r.formation_error_mean for r in rs]),
            "meta": self.meta,
        }
