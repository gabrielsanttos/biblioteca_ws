"""Converte um Layout em SDF (um modelo estático com todas as paredes e obstáculos).

Os marcadores (pisos coloridos por sala, vão, porta e objetivo) são só visuais e
ficam rentes ao chão (z < 1 cm) para não aparecerem no LiDAR (que fica a ~0.28 m).
"""
from __future__ import annotations

from typing import List

from .room_generator import Box, Cylinder, Layout

_COLORS = {
    "wall": "0.55 0.55 0.58 1",
    "inner_wall": "0.25 0.27 0.33 1",
    "obstacle_box": "0.90 0.45 0.10 1",
    "obstacle_cylinder": "0.85 0.30 0.10 1",
    "obstacle_wall": "0.60 0.35 0.20 1",
}
_FLOORS = ["0.93 0.93 0.88 1", "0.86 0.90 0.95 1"]


def _material(rgba: str) -> str:
    return (f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def _box_elems(name: str, b: Box, h: float, z0: float = 0.0, collide: bool = True,
               rgba: str = None) -> str:
    rgba = rgba or _COLORS.get(b.kind, "0.6 0.6 0.6 1")
    pose = f"<pose>{b.cx:.4f} {b.cy:.4f} {z0 + h / 2:.4f} 0 0 0</pose>"
    geom = f"<geometry><box><size>{b.sx:.4f} {b.sy:.4f} {h:.4f}</size></box></geometry>"
    s = ""
    if collide:
        s += f'<collision name="{name}_c">{pose}{geom}</collision>'
    s += f'<visual name="{name}_v">{pose}{geom}{_material(rgba)}</visual>'
    return s


def _cyl_elems(name: str, c: Cylinder, h: float, z0: float = 0.0, collide: bool = True,
               rgba: str = None) -> str:
    rgba = rgba or _COLORS.get(c.kind, "0.6 0.6 0.6 1")
    pose = f"<pose>{c.cx:.4f} {c.cy:.4f} {z0 + h / 2:.4f} 0 0 0</pose>"
    geom = f"<geometry><cylinder><radius>{c.r:.4f}</radius><length>{h:.4f}</length></cylinder></geometry>"
    s = ""
    if collide:
        s += f'<collision name="{name}_c">{pose}{geom}</collision>'
    s += f'<visual name="{name}_v">{pose}{geom}{_material(rgba)}</visual>'
    return s


def layout_to_sdf(layout: Layout, model_name: str = "rooms") -> str:
    cfg = layout.config
    H = cfg.wall_height
    parts: List[str] = []
    for i, w in enumerate(layout.walls):
        parts.append(_box_elems(f"wall{i}", w, H))
    for i, o in enumerate(layout.obstacles):
        if isinstance(o, Box):
            parts.append(_box_elems(f"obs{i}", o, H * (0.6 if o.kind == "obstacle_box" else 1.0)))
        else:
            parts.append(_cyl_elems(f"obs{i}", o, H * 0.6))
    # marcadores visuais rentes ao chão
    for r in layout.rooms:
        floor = Box(r.x0 + r.width / 2, r.height / 2, r.width, r.height, "floor")
        parts.append(_box_elems(f"floor{r.index}", floor, 0.002, 0.001, False, _FLOORS[r.index % 2]))
        gx, gy = r.gap_center
        parts.append(_box_elems(f"gapmark{r.index}", Box(gx, gy, r.gap_width, 0.25, "mark"),
                                0.002, 0.004, False, "1.0 0.85 0.2 1"))
        dx, dy = r.exit_center
        dw = r.exit_door[1] - r.exit_door[0]
        parts.append(_box_elems(f"doormark{r.index}", Box(dx, dy, 0.25, dw, "mark"),
                                0.002, 0.004, False, "0.2 0.5 1.0 1"))
    gx, gy = layout.final_goal
    parts.append(_cyl_elems("goal", Cylinder(gx, gy, 0.35, "goal"), 0.004, 0.004, False,
                            "0.1 0.8 0.3 1"))
    body = "\n".join(parts)
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{model_name}">
    <static>true</static>
    <link name="structure">
{body}
    </link>
  </model>
</sdf>
"""
