"""Gerador procedural de salas encadeadas (sem dependência de ROS).

Cada sala reproduz o ambiente da Figure 2 do artigo "Hybrid Reinforcement
Learning Architecture with Geometric Curriculum Learning" (SEMISH 2026):

* sala retangular (nominal 8 x 8 m);
* parede interna horizontal com um vão (gap), na altura y_w em [3.5, 5.0] m
  (escalada pela altura da sala);
* porta de saída na parede direita, do outro lado da parede interna;
* líder nasce na zona "de entrada" e o seguidor fica d_des = 0.90 m atrás.

As salas são encadeadas no eixo x: a porta de saída da sala k é a porta de
entrada da sala k+1 (parede compartilhada). Para manter a sequência
"zona de entrada -> vão -> porta", as salas ímpares são espelhadas em y:
nas salas pares a entrada fica em cima e a saída embaixo; nas ímpares, o contrário.

Toda a aleatoriedade vem de ``random.Random`` com sementes derivadas de
``(seed, índice da sala)``, então a mesma seed gera exatamente o mesmo mapa
em qualquer máquina (modo de avaliação reproduzível).
"""
from __future__ import annotations

import json
import math
import random
from collections import deque
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

# --------------------------------------------------------------------------
# Configuração (valores do artigo + extensões marcadas como tal)
# --------------------------------------------------------------------------


@dataclass
class GeneratorConfig:
    # Geometria nominal do artigo (Figure 2 / Seção 4)
    nominal_size: float = 8.0               # sala 8 x 8 m
    inner_wall_y_nominal: float = 4.0       # para H = 8 m
    inner_wall_y_min: float = 3.5           # Fase 3: y_w em [3.5, 5.0] m (H = 8 m)
    inner_wall_y_max: float = 5.0
    gap_easy: float = 3.0                   # Fase 1
    gap_hard: float = 2.0                   # Fases 2 (fim) e 3
    door_easy: float = 2.0
    door_hard: float = 1.0
    door_nominal_offset: float = 1.25       # centro da porta a partir do piso (Fig. 2)
    d_des: float = 0.90                     # distância de formação
    leader_spawn_nominal: Tuple[float, float, float] = (2.0, 6.0, 0.0)  # (x, y, yaw) p/ H = 8
    goal_offset_nominal: float = 1.5        # objetivo final além da parede direita

    # Extensões deste trabalho (o artigo usava sala fixa 8 x 8 sem obstáculos)
    size_min: float = 7.0
    size_max: float = 9.0
    spawn_yaw_max: float = math.pi / 3
    goal_offset_min: float = 1.0
    goal_offset_max: float = 2.0
    goal_lateral_jitter: float = 0.3
    max_obstacles: int = 3                  # por sala, com força de randomização = 1
    min_obstacles: int = 0
    obstacle_box_size: Tuple[float, float] = (0.3, 0.8)
    obstacle_cyl_radius: Tuple[float, float] = (0.15, 0.35)
    obstacle_wall_length: Tuple[float, float] = (0.8, 2.0)
    obstacle_wall_thickness: float = 0.10
    obstacle_keepout_spawn: float = 1.2
    obstacle_keepout_door: float = 1.3
    obstacle_keepout_gap: float = 0.8       # somado a metade do vão
    obstacle_attempts: int = 40

    # Construção
    wall_thickness: float = 0.10
    wall_height: float = 1.0
    door_margin_floor: float = 0.25         # folga da porta até piso/teto
    door_margin_inner: float = 0.30         # folga da porta até a parede interna
    clearance_radius: float = 0.38          # raio do P3AT (~0.36 m) + folga, p/ validar passagem
    grid_resolution: float = 0.05
    room_shape_attempts: int = 30

    @classmethod
    def from_dict(cls, d: Optional[dict]) -> "GeneratorConfig":
        cfg = cls()
        for k, v in (d or {}).items():
            if not hasattr(cfg, k):
                raise KeyError(f"parâmetro desconhecido do gerador: {k}")
            cur = getattr(cfg, k)
            if isinstance(cur, tuple):
                v = tuple(v)
            elif isinstance(cur, float):
                v = float(v)
            elif isinstance(cur, int):
                v = int(v)
            setattr(cfg, k, v)
        return cfg


@dataclass
class Difficulty:
    strength: float     # força da randomização de domínio, 0..1
    gap_width: float
    door_width: float
    phase: int
    progress: float


def curriculum(phase: int, progress: float = 1.0, cfg: GeneratorConfig = None,
               strength: Optional[float] = None, gap_width: Optional[float] = None,
               door_width: Optional[float] = None) -> Difficulty:
    """Parâmetros do Geometric Curriculum Learning (Seção 4 do artigo).

    Fase 1: geometria fixa, vão 3.0 m, porta 2.0 m, sem randomização.
    Fase 2: força 0 -> 1 linear em ``progress``; vão 3.0 -> 2.0; porta 2.0 -> 1.0.
    Fase 3: randomização total, vão 2.0 m, porta 1.0 m.
    Valores >= 0 em strength/gap_width/door_width sobrescrevem a fase.
    """
    cfg = cfg or GeneratorConfig()
    p = min(max(float(progress), 0.0), 1.0)
    if phase == 1:
        s, g, d = 0.0, cfg.gap_easy, cfg.door_easy
    elif phase == 2:
        s = p
        g = cfg.gap_easy + (cfg.gap_hard - cfg.gap_easy) * p
        d = cfg.door_easy + (cfg.door_hard - cfg.door_easy) * p
    elif phase == 3:
        s, g, d = 1.0, cfg.gap_hard, cfg.door_hard
    else:
        raise ValueError("phase deve ser 1, 2 ou 3")
    if strength is not None and strength >= 0:
        s = min(float(strength), 1.0)
    if gap_width is not None and gap_width > 0:
        g = float(gap_width)
    if door_width is not None and door_width > 0:
        d = float(door_width)
    return Difficulty(s, g, d, int(phase), p)


# --------------------------------------------------------------------------
# Geometria
# --------------------------------------------------------------------------


@dataclass
class Box:
    """Caixa alinhada aos eixos (centro, tamanho)."""
    cx: float
    cy: float
    sx: float
    sy: float
    kind: str = "wall"      # wall | inner_wall | obstacle_box | obstacle_wall
    room: int = -1

    def distance(self, x: float, y: float) -> float:
        dx = max(abs(x - self.cx) - self.sx / 2.0, 0.0)
        dy = max(abs(y - self.cy) - self.sy / 2.0, 0.0)
        return math.hypot(dx, dy)

    def bbox(self) -> Tuple[float, float, float, float]:
        return (self.cx - self.sx / 2, self.cy - self.sy / 2,
                self.cx + self.sx / 2, self.cy + self.sy / 2)


@dataclass
class Cylinder:
    cx: float
    cy: float
    r: float
    kind: str = "obstacle_cylinder"
    room: int = -1

    def distance(self, x: float, y: float) -> float:
        return max(math.hypot(x - self.cx, y - self.cy) - self.r, 0.0)

    def bbox(self) -> Tuple[float, float, float, float]:
        return (self.cx - self.r, self.cy - self.r, self.cx + self.r, self.cy + self.r)


Shape = object  # Box | Cylinder


@dataclass
class Room:
    index: int
    x0: float
    width: float
    height: float
    mirrored: bool              # True nas salas ímpares (entrada embaixo, saída em cima)
    inner_wall_y: float
    gap_x0: float               # início do vão (relativo a x0)
    gap_width: float
    entry_door: Optional[Tuple[float, float]] = None   # (y0, y1) na parede esquerda
    exit_door: Tuple[float, float] = (0.0, 0.0)        # (y0, y1) na parede direita

    @property
    def x1(self) -> float:
        return self.x0 + self.width

    @property
    def gap_center(self) -> Tuple[float, float]:
        return (self.x0 + self.gap_x0 + self.gap_width / 2.0, self.inner_wall_y)

    @property
    def exit_center(self) -> Tuple[float, float]:
        return (self.x1, 0.5 * (self.exit_door[0] + self.exit_door[1]))

    @property
    def entry_center(self) -> Optional[Tuple[float, float]]:
        if self.entry_door is None:
            return None
        return (self.x0, 0.5 * (self.entry_door[0] + self.entry_door[1]))

    def in_exit_zone(self, y: float) -> bool:
        """True se y está do lado da parede interna onde fica a porta de saída."""
        return y > self.inner_wall_y if self.mirrored else y < self.inner_wall_y


@dataclass
class Layout:
    seed: int
    num_salas: int
    difficulty: Difficulty
    rooms: List[Room]
    walls: List[Box]
    obstacles: List[Shape]
    leader_spawn: Tuple[float, float, float]
    follower_spawn: Tuple[float, float, float]
    final_goal: Tuple[float, float]
    config: GeneratorConfig = field(default_factory=GeneratorConfig)

    # ------------------------------------------------------------ consultas
    @property
    def shapes(self) -> List[Shape]:
        return list(self.walls) + list(self.obstacles)

    @property
    def x_end(self) -> float:
        return self.rooms[-1].x1

    def room_index_at(self, x: float) -> int:
        """Índice da sala que contém x (num_salas se já saiu da última; -1 antes da 1ª)."""
        if x < self.rooms[0].x0:
            return -1
        for r in self.rooms:
            if x < r.x1:
                return r.index
        return len(self.rooms)

    def clearance(self, x: float, y: float) -> Tuple[float, Optional[str]]:
        best, kind = float("inf"), None
        for s in self.shapes:
            d = s.distance(x, y)
            if d < best:
                best, kind = d, s.kind
        return best, kind

    def footprint_collision(self, x: float, y: float, yaw: float, length: float,
                            width: float, margin: float = 0.0) -> Optional[str]:
        """Testa a pegada retangular do robô (amostrada no perímetro) contra o mapa.

        Retorna o tipo da geometria atingida ou None.
        """
        c, s = math.cos(yaw), math.sin(yaw)
        hl, hw = length / 2.0, width / 2.0
        pts = []
        n = 4
        for i in range(n + 1):
            t = -1 + 2 * i / n
            pts += [(hl, t * hw), (-hl, t * hw), (t * hl, hw), (t * hl, -hw)]
        for px, py in pts:
            wx, wy = x + c * px - s * py, y + s * px + c * py
            for sh in self.shapes:
                if sh.distance(wx, wy) <= margin:
                    return sh.kind
        return None

    def checkpoints(self) -> List[dict]:
        out = []
        for r in self.rooms:
            gx, gy = r.gap_center
            dx, dy = r.exit_center
            out.append({"room": r.index, "gap": [gx, gy], "door": [dx, dy]})
        return out

    # --------------------------------------------------------- serialização
    def to_dict(self) -> dict:
        def shape_d(s):
            d = asdict(s)
            d["type"] = "box" if isinstance(s, Box) else "cylinder"
            return d
        return {
            "seed": self.seed,
            "num_salas": self.num_salas,
            "difficulty": asdict(self.difficulty),
            "rooms": [asdict(r) for r in self.rooms],
            "walls": [shape_d(w) for w in self.walls],
            "obstacles": [shape_d(o) for o in self.obstacles],
            "leader_spawn": list(self.leader_spawn),
            "follower_spawn": list(self.follower_spawn),
            "final_goal": list(self.final_goal),
            "checkpoints": self.checkpoints(),
            "config": asdict(self.config),
        }

    def to_json(self, indent: int = 1) -> str:
        return json.dumps(self.to_dict(), indent=indent)

    @classmethod
    def from_dict(cls, d: dict) -> "Layout":
        def shape(o):
            o = dict(o)
            t = o.pop("type")
            return Box(**o) if t == "box" else Cylinder(**o)
        rooms = []
        for r in d["rooms"]:
            r = dict(r)
            r["entry_door"] = tuple(r["entry_door"]) if r["entry_door"] else None
            r["exit_door"] = tuple(r["exit_door"])
            rooms.append(Room(**r))
        return cls(
            seed=d["seed"], num_salas=d["num_salas"],
            difficulty=Difficulty(**d["difficulty"]), rooms=rooms,
            walls=[shape(w) for w in d["walls"]],
            obstacles=[shape(o) for o in d["obstacles"]],
            leader_spawn=tuple(d["leader_spawn"]),
            follower_spawn=tuple(d["follower_spawn"]),
            final_goal=tuple(d["final_goal"]),
            config=GeneratorConfig.from_dict(d.get("config")),
        )

    @classmethod
    def from_json(cls, s: str) -> "Layout":
        return cls.from_dict(json.loads(s))


# --------------------------------------------------------------------------
# Amostragem
# --------------------------------------------------------------------------


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _room_rng(seed: int, k: int, tag: str = "room") -> random.Random:
    # Semente em string -> hash SHA-512 estável entre plataformas/versões do Python 3
    return random.Random(f"{seed}:{tag}:{k}")


def _sample_room_shape(k: int, rng: random.Random, diff: Difficulty, cfg: GeneratorConfig):
    s = diff.strength
    W = _lerp(cfg.nominal_size, rng.uniform(cfg.size_min, cfg.size_max), s)
    H = _lerp(cfg.nominal_size, rng.uniform(cfg.size_min, cfg.size_max), s)
    # fração da altura da parede interna medida a partir do piso (sala par)
    f_nom = cfg.inner_wall_y_nominal / cfg.nominal_size
    f = _lerp(f_nom, rng.uniform(cfg.inner_wall_y_min / cfg.nominal_size,
                                 cfg.inner_wall_y_max / cfg.nominal_size), s)
    mirrored = (k % 2 == 1)
    yw = (1.0 - f) * H if mirrored else f * H
    gw = min(diff.gap_width, W - cfg.wall_thickness - 0.2)
    lo, hi = cfg.wall_thickness / 2, W - cfg.wall_thickness / 2 - gw
    nominal_gx = hi                                    # vão encostado na parede direita (Fig. 2)
    gx = _clamp(_lerp(nominal_gx, rng.uniform(lo, hi), s), lo, hi)
    return W, H, yw, gx, gw, mirrored


def _door_interval(a: Room, b_yw: float, b_H: float, cfg: GeneratorConfig) -> Tuple[float, float]:
    """Faixa vertical onde pode ficar a porta entre a sala ``a`` e a próxima."""
    T = cfg.wall_thickness
    if not a.mirrored:   # sala par: saída embaixo das duas paredes internas
        lo = T / 2 + cfg.door_margin_floor
        hi = min(a.inner_wall_y, b_yw) - T / 2 - cfg.door_margin_inner
    else:                # sala ímpar: saída em cima
        lo = max(a.inner_wall_y, b_yw) + T / 2 + cfg.door_margin_inner
        hi = min(a.height, b_H) - T / 2 - cfg.door_margin_floor
    return lo, hi


def _sample_door(room: Room, lo: float, hi: float, dw: float, rng: random.Random,
                 diff: Difficulty, cfg: GeneratorConfig) -> Tuple[float, float]:
    cmin, cmax = lo + dw / 2, hi - dw / 2
    nominal = (room.height - cfg.door_nominal_offset) if room.mirrored else cfg.door_nominal_offset
    c = _clamp(_lerp(nominal, rng.uniform(cmin, cmax), diff.strength), cmin, cmax)
    return (c - dw / 2, c + dw / 2)


def _build_walls(rooms: List[Room], cfg: GeneratorConfig) -> List[Box]:
    T = cfg.wall_thickness
    walls: List[Box] = []

    def hwall(xa, xb, y, kind="wall", room=-1):
        if xb - xa > 0.02:
            walls.append(Box((xa + xb) / 2, y, xb - xa, T, kind, room))

    def vwall(x, ya, yb, room=-1):
        if yb - ya > 0.02:
            walls.append(Box(x, (ya + yb) / 2, T, yb - ya, "wall", room))

    for r in rooms:
        hwall(r.x0 - T / 2, r.x1 + T / 2, 0.0, room=r.index)           # piso
        hwall(r.x0 - T / 2, r.x1 + T / 2, r.height, room=r.index)      # teto
        # parede interna com vão
        gx0 = r.x0 + r.gap_x0
        hwall(r.x0 + T / 2, gx0, r.inner_wall_y, "inner_wall", r.index)
        hwall(gx0 + r.gap_width, r.x1 - T / 2, r.inner_wall_y, "inner_wall", r.index)

    # parede esquerda da sala 0 (fechada)
    vwall(rooms[0].x0, -T / 2, rooms[0].height + T / 2, room=0)
    # paredes compartilhadas e parede final
    for i, r in enumerate(rooms):
        top = max(r.height, rooms[i + 1].height) if i + 1 < len(rooms) else r.height
        d0, d1 = r.exit_door
        vwall(r.x1, -T / 2, d0, room=r.index)
        vwall(r.x1, d1, top + T / 2, room=r.index)
    return walls


# ---------------------------------------------------------- validação (BFS)


def _passable(shapes: Sequence[Shape], start: Tuple[float, float], goals: Sequence[Tuple[float, float]],
              bounds: Tuple[float, float, float, float], radius: float, res: float) -> bool:
    """BFS numa grade de ocupação inflada pelo raio do robô."""
    xmin, ymin, xmax, ymax = bounds
    nx = int(math.ceil((xmax - xmin) / res)) + 1
    ny = int(math.ceil((ymax - ymin) / res)) + 1
    occ = bytearray(nx * ny)
    for sh in shapes:
        bx0, by0, bx1, by1 = sh.bbox()
        i0 = max(int((bx0 - radius - xmin) / res) - 1, 0)
        i1 = min(int((bx1 + radius - xmin) / res) + 1, nx - 1)
        j0 = max(int((by0 - radius - ymin) / res) - 1, 0)
        j1 = min(int((by1 + radius - ymin) / res) + 1, ny - 1)
        if i0 > i1 or j0 > j1:
            continue
        for j in range(j0, j1 + 1):
            y = ymin + j * res
            row = j * nx
            for i in range(i0, i1 + 1):
                if not occ[row + i] and sh.distance(xmin + i * res, y) < radius:
                    occ[row + i] = 1

    def cell(p):
        return (int(round((p[0] - xmin) / res)), int(round((p[1] - ymin) / res)))

    si, sj = cell(start)
    if not (0 <= si < nx and 0 <= sj < ny) or occ[sj * nx + si]:
        return False
    targets = set()
    for g in goals:
        gi, gj = cell(g)
        if not (0 <= gi < nx and 0 <= gj < ny) or occ[gj * nx + gi]:
            return False
        targets.add(gj * nx + gi)
    seen = bytearray(nx * ny)
    seen[sj * nx + si] = 1
    q = deque([sj * nx + si])
    found = set()
    nbr = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
    while q:
        idx = q.popleft()
        if idx in targets:
            found.add(idx)
            if found == targets:
                return True
        i, j = idx % nx, idx // nx
        for di, dj in nbr:
            a, b = i + di, j + dj
            if 0 <= a < nx and 0 <= b < ny:
                n = b * nx + a
                if not seen[n] and not occ[n]:
                    seen[n] = 1
                    q.append(n)
    return False


def _room_route(layout_rooms: List[Room], k: int, leader, follower, cfg: GeneratorConfig):
    r = layout_rooms[k]
    if k == 0:
        start = leader[:2]
        extra = [follower[:2]]
    else:
        ex, ey = r.entry_center
        start = (ex + 0.5, ey)
        extra = []
    gx, gy = r.gap_center
    dx, dy = r.exit_center
    goals = extra + [(gx, gy), (dx + 0.5, dy)]
    return start, goals


def _room_bounds(rooms: List[Room], k: int) -> Tuple[float, float, float, float]:
    r = rooms[k]
    hmax = max(x.height for x in rooms[max(0, k - 1):k + 2])
    return (r.x0 - 0.8, -0.4, r.x1 + 0.8, hmax + 0.4)


# --------------------------------------------------------------------------
# API principal
# --------------------------------------------------------------------------


def generate_layout(num_salas: int, seed: int, phase: int = 3, progress: float = 1.0,
                    strength: Optional[float] = None, gap_width: Optional[float] = None,
                    door_width: Optional[float] = None, max_obstacles: Optional[int] = None,
                    cfg: Optional[GeneratorConfig] = None) -> Layout:
    """Gera um circuito de ``num_salas`` salas encadeadas, determinístico em ``seed``."""
    if num_salas < 1:
        raise ValueError("num_salas deve ser >= 1")
    cfg = cfg or GeneratorConfig()
    if max_obstacles is not None and max_obstacles >= 0:
        cfg = GeneratorConfig.from_dict({**asdict(cfg), "max_obstacles": int(max_obstacles)})
    diff = curriculum(phase, progress, cfg, strength, gap_width, door_width)
    T = cfg.wall_thickness

    # 1) formas das salas + portas (sequencial: a porta k depende da sala k+1)
    rooms: List[Room] = []
    rngs = [_room_rng(seed, k) for k in range(num_salas)]
    W, H, yw, gx, gw, mir = _sample_room_shape(0, rngs[0], diff, cfg)
    rooms.append(Room(0, 0.0, W, H, mir, yw, gx, gw))
    for k in range(num_salas):
        a = rooms[k]
        if k + 1 < num_salas:
            rng_b = rngs[k + 1]
            ok = False
            for _ in range(cfg.room_shape_attempts):
                Wb, Hb, ywb, gxb, gwb, mirb = _sample_room_shape(k + 1, rng_b, diff, cfg)
                lo, hi = _door_interval(a, ywb, Hb, cfg)
                if hi - lo >= diff.door_width:
                    ok = True
                    break
            if not ok:   # recurso final: mesma altura de parede interna da sala anterior
                Hb = max(Hb, a.height)
                ywb = a.inner_wall_y
                lo, hi = _door_interval(a, ywb, Hb, cfg)
                if hi - lo < diff.door_width:
                    raise RuntimeError(
                        f"porta de {diff.door_width:.2f} m não cabe entre as salas {k} e {k+1}; "
                        "reduza door_width ou aumente size_min")
            a.exit_door = _sample_door(a, lo, hi, diff.door_width, rngs[k], diff, cfg)
            rooms.append(Room(k + 1, a.x1, Wb, Hb, mirb, ywb, gxb, gwb, entry_door=a.exit_door))
        else:
            lo, hi = _door_interval(a, a.inner_wall_y, a.height, cfg)
            a.exit_door = _sample_door(a, lo, hi, diff.door_width, rngs[k], diff, cfg)

    walls = _build_walls(rooms, cfg)

    # 2) spawn do líder/seguidor (sala 0, zona de entrada = acima da parede interna)
    r0 = rooms[0]
    rs = _room_rng(seed, 0, "spawn")
    s = diff.strength
    nx_, ny_, nyaw = cfg.leader_spawn_nominal
    ny_ = r0.height - (cfg.nominal_size - ny_)      # mesma distância do teto
    leader = follower = None
    for _ in range(60):
        lx = _lerp(nx_, rs.uniform(1.0, max(1.0, 0.6 * r0.width)), s)
        ly = _lerp(ny_, rs.uniform(r0.inner_wall_y + 0.9, r0.height - 0.8), s)
        lyaw = _lerp(nyaw, rs.uniform(-cfg.spawn_yaw_max, cfg.spawn_yaw_max), s)
        ly = _clamp(ly, r0.inner_wall_y + 0.6, r0.height - 0.6)
        fx, fy = lx - cfg.d_des * math.cos(lyaw), ly - cfg.d_des * math.sin(lyaw)
        if (fx >= 0.55 and r0.inner_wall_y + 0.55 <= fy <= r0.height - 0.55
                and lx <= r0.width - 0.6):
            leader, follower = (lx, ly, lyaw), (fx, fy, lyaw)
            break
    if leader is None:
        lx, ly = nx_, _clamp(ny_, r0.inner_wall_y + 0.6, r0.height - 0.6)
        leader, follower = (lx, ly, 0.0), (lx - cfg.d_des, ly, 0.0)

    # 3) objetivo final além da última porta
    rl = rooms[-1]
    rg = _room_rng(seed, 0, "goal")
    off = _lerp(cfg.goal_offset_nominal, rg.uniform(cfg.goal_offset_min, cfg.goal_offset_max), s)
    jit = _lerp(0.0, rg.uniform(-cfg.goal_lateral_jitter, cfg.goal_lateral_jitter), s)
    ex, ey = rl.exit_center
    final_goal = (ex + off, ey + jit)

    # 4) obstáculos por sala, mantendo passagem livre
    obstacles: List[Shape] = []
    for r in rooms:
        ro = _room_rng(seed, r.index, "obstacles")
        n_max = int(round(cfg.max_obstacles * s))
        n = ro.randint(min(cfg.min_obstacles, n_max), n_max) if n_max > 0 else 0
        keep = []
        if r.index == 0:
            keep += [(leader[0], leader[1], cfg.obstacle_keepout_spawn),
                     (follower[0], follower[1], cfg.obstacle_keepout_spawn)]
        if r.entry_door:
            keep.append((*r.entry_center, cfg.obstacle_keepout_door))
        keep.append((*r.exit_center, cfg.obstacle_keepout_door))
        keep.append((*r.gap_center, r.gap_width / 2 + cfg.obstacle_keepout_gap))
        start, goals = _room_route(rooms, r.index, leader, follower, cfg)
        bounds = _room_bounds(rooms, r.index)
        local_walls = [w for w in walls if w.bbox()[2] >= bounds[0] - 0.5 and w.bbox()[0] <= bounds[2] + 0.5]
        placed: List[Shape] = []
        for _ in range(n):
            for _try in range(cfg.obstacle_attempts):
                cand = _sample_obstacle(r, ro, cfg)
                if any(cand.distance(kx, ky) < kr for kx, ky, kr in keep):
                    continue
                if any(_shapes_overlap(cand, w, 0.05) for w in local_walls + placed):
                    continue
                if _passable(local_walls + placed + [cand], start, goals, bounds,
                             cfg.clearance_radius, cfg.grid_resolution):
                    placed.append(cand)
                    break
        obstacles += placed

    layout = Layout(seed, num_salas, diff, rooms, walls, obstacles, leader, follower,
                    final_goal, cfg)
    return layout


def _sample_obstacle(r: Room, rng: random.Random, cfg: GeneratorConfig) -> Shape:
    kind = rng.choice(["box", "cylinder", "wall"])
    m = 0.4
    x = rng.uniform(r.x0 + m, r.x1 - m)
    y = rng.uniform(m, r.height - m)
    if kind == "box":
        sx = rng.uniform(*cfg.obstacle_box_size)
        sy = rng.uniform(*cfg.obstacle_box_size)
        return Box(x, y, sx, sy, "obstacle_box", r.index)
    if kind == "cylinder":
        return Cylinder(x, y, rng.uniform(*cfg.obstacle_cyl_radius), "obstacle_cylinder", r.index)
    L = rng.uniform(*cfg.obstacle_wall_length)
    t = cfg.obstacle_wall_thickness
    if rng.random() < 0.5:
        return Box(x, y, L, t, "obstacle_wall", r.index)
    return Box(x, y, t, L, "obstacle_wall", r.index)


def _shapes_overlap(a: Shape, b: Shape, margin: float) -> bool:
    ax0, ay0, ax1, ay1 = a.bbox()
    bx0, by0, bx1, by1 = b.bbox()
    return not (ax1 + margin < bx0 or bx1 + margin < ax0 or ay1 + margin < by0 or by1 + margin < ay0)


def validate_layout(layout: Layout, res: Optional[float] = None) -> bool:
    """Confere se líder e seguidor conseguem ir do spawn ao objetivo final passando por
    todos os vãos e portas (BFS global, mais lento; usado nos testes)."""
    cfg = layout.config
    res = res or cfg.grid_resolution
    hmax = max(r.height for r in layout.rooms)
    bounds = (-0.6, -0.4, layout.final_goal[0] + 1.0, hmax + 0.4)
    goals = [r.gap_center for r in layout.rooms] + [layout.final_goal]
    return (_passable(layout.shapes, layout.leader_spawn[:2], goals, bounds, cfg.clearance_radius, res)
            and _passable(layout.shapes, layout.follower_spawn[:2], [layout.final_goal], bounds,
                          cfg.clearance_radius, res))


def episode_seed(base_seed: int, episode: int) -> int:
    """Seed do episódio no modo de avaliação: base_seed + episódio (mapas idênticos entre modelos)."""
    return int(base_seed) + int(episode)
