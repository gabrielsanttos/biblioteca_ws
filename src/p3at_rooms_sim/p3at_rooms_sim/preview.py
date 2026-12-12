"""Gera uma vista de cima (SVG) dos mapas, sem abrir o Gazebo.

Exemplos:
  ros2 run p3at_rooms_sim preview_rooms --num-salas 4 --seed 42 --episodes 3 --out /tmp/mapas
  ros2 run p3at_rooms_sim preview_rooms --layout logs/rooms/<run>/layouts/ep_0001.json \
      --trajectory logs/rooms/<run>/trajectories/ep_0001.csv --out /tmp/ep1
"""
from __future__ import annotations

import argparse
import csv
import math
import os
from typing import List, Optional, Tuple

from .room_generator import Box, Layout, episode_seed, generate_layout

SCALE = 50.0  # px por metro


def layout_to_svg(layout: Layout, trajectory: Optional[List[dict]] = None, title: str = "") -> str:
    hmax = max(r.height for r in layout.rooms)
    xmax = layout.final_goal[0] + 1.0
    xmin, ymin, ymax = -1.0, -1.0, hmax + 1.0
    W, H = (xmax - xmin) * SCALE, (ymax - ymin) * SCALE + 30

    def X(x):
        return (x - xmin) * SCALE

    def Y(y):
        return (ymax - y) * SCALE + 30

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}" height="{H:.0f}" '
           f'viewBox="0 0 {W:.0f} {H:.0f}" font-family="sans-serif">',
           f'<rect width="100%" height="100%" fill="white"/>']
    d = layout.difficulty
    head = title or (f"seed={layout.seed}  salas={layout.num_salas}  fase={d.phase}  "
                     f"força={d.strength:.2f}  vão={d.gap_width:.2f} m  porta={d.door_width:.2f} m")
    out.append(f'<text x="8" y="20" font-size="15">{head}</text>')
    fills = ["#f3f1e7", "#e4ecf5"]
    for r in layout.rooms:
        out.append(f'<rect x="{X(r.x0):.1f}" y="{Y(r.height):.1f}" width="{r.width * SCALE:.1f}" '
                   f'height="{r.height * SCALE:.1f}" fill="{fills[r.index % 2]}"/>')
        out.append(f'<text x="{X(r.x0) + 6:.1f}" y="{Y(r.height) + 16:.1f}" font-size="13" '
                   f'fill="#555">Sala {r.index + 1}</text>')
        gx, gy = r.gap_center
        out.append(f'<line x1="{X(gx - r.gap_width / 2):.1f}" y1="{Y(gy):.1f}" '
                   f'x2="{X(gx + r.gap_width / 2):.1f}" y2="{Y(gy):.1f}" stroke="#f2b705" '
                   f'stroke-width="6" stroke-opacity="0.6"/>')
        dx, dy = r.exit_center
        out.append(f'<line x1="{X(dx):.1f}" y1="{Y(r.exit_door[0]):.1f}" x2="{X(dx):.1f}" '
                   f'y2="{Y(r.exit_door[1]):.1f}" stroke="#2f7de1" stroke-width="6" stroke-opacity="0.6"/>')
    colors = {"wall": "#2b2f3a", "inner_wall": "#2b2f3a", "obstacle_box": "#e07a1f",
              "obstacle_wall": "#9b5a2e", "obstacle_cylinder": "#d4521a"}
    for s in layout.shapes:
        c = colors.get(s.kind, "#444")
        if isinstance(s, Box):
            x0, y0, x1, y1 = s.bbox()
            out.append(f'<rect x="{X(x0):.1f}" y="{Y(y1):.1f}" width="{(x1 - x0) * SCALE:.1f}" '
                       f'height="{(y1 - y0) * SCALE:.1f}" fill="{c}"/>')
        else:
            out.append(f'<circle cx="{X(s.cx):.1f}" cy="{Y(s.cy):.1f}" r="{s.r * SCALE:.1f}" fill="{c}"/>')

    def robot(p, color, label):
        x, y, yaw = p
        hx, hy = x + 0.35 * math.cos(yaw), y + 0.35 * math.sin(yaw)
        return (f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="{0.25 * SCALE:.1f}" fill="{color}"/>'
                f'<line x1="{X(x):.1f}" y1="{Y(y):.1f}" x2="{X(hx):.1f}" y2="{Y(hy):.1f}" '
                f'stroke="black" stroke-width="2"/>'
                f'<text x="{X(x) - 4:.1f}" y="{Y(y) + 5:.1f}" font-size="13" fill="white">{label}</text>')

    if trajectory:
        for key, color in (("leader", "#1f5fd6"), ("follower", "#d62f2f")):
            pts = " ".join(f"{X(float(r[key + '_x'])):.1f},{Y(float(r[key + '_y'])):.1f}"
                           for r in trajectory)
            out.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="2"/>')
    out.append(robot(layout.follower_spawn, "#d62f2f", "F"))
    out.append(robot(layout.leader_spawn, "#1f5fd6", "L"))
    gx, gy = layout.final_goal
    out.append(f'<text x="{X(gx) - 9:.1f}" y="{Y(gy) + 8:.1f}" font-size="24" fill="#18a34a">★</text>')
    out.append("</svg>")
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Vista de cima dos mapas de salas encadeadas (SVG)")
    ap.add_argument("--num-salas", type=int, default=3)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--episodes", type=int, default=1, help="gera seed, seed+1, ... (modo avaliação)")
    ap.add_argument("--phase", type=int, default=3)
    ap.add_argument("--progress", type=float, default=1.0, help="progresso dentro da fase 2 (0..1)")
    ap.add_argument("--max-obstacles", type=int, default=-1)
    ap.add_argument("--layout", help="JSON de layout salvo pelo episode_manager")
    ap.add_argument("--trajectory", help="CSV de trajetória do episódio (sobreposto ao mapa)")
    ap.add_argument("--out", default="mapas_preview")
    a = ap.parse_args(argv)
    os.makedirs(a.out, exist_ok=True)
    if a.layout:
        with open(a.layout) as f:
            lay = Layout.from_json(f.read())
        traj = None
        if a.trajectory:
            with open(a.trajectory) as f:
                traj = list(csv.DictReader(f))
        path = os.path.join(a.out, os.path.splitext(os.path.basename(a.layout))[0] + ".svg")
        with open(path, "w") as f:
            f.write(layout_to_svg(lay, traj))
        print(path)
        return
    for ep in range(a.episodes):
        s = episode_seed(a.seed, ep)
        lay = generate_layout(a.num_salas, s, a.phase, a.progress, max_obstacles=a.max_obstacles)
        path = os.path.join(a.out, f"mapa_seed{s}_salas{a.num_salas}.svg")
        with open(path, "w") as f:
            f.write(layout_to_svg(lay))
        print(path)


if __name__ == "__main__":
    main()
