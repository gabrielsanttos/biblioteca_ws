"""Testes do gerador (não precisam de ROS nem do Gazebo).

PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q test/
"""
import math
import xml.etree.ElementTree as ET

import pytest

from p3at_rooms_sim.layout_sdf import layout_to_sdf
from p3at_rooms_sim.robot_sdf import p3at_sdf
from p3at_rooms_sim.room_generator import (GeneratorConfig, Layout, curriculum, episode_seed,
                                           generate_layout, validate_layout)


def test_mesma_seed_mesmo_mapa():
    a = generate_layout(5, 123, phase=3)
    b = generate_layout(5, 123, phase=3)
    assert a.to_json() == b.to_json()


def test_seeds_diferentes_mapas_diferentes():
    assert generate_layout(3, 1).to_json() != generate_layout(3, 2).to_json()


def test_fase1_e_a_geometria_fixa_do_artigo():
    lay = generate_layout(1, 999, phase=1)
    r = lay.rooms[0]
    assert (r.width, r.height) == (8.0, 8.0)
    assert r.inner_wall_y == pytest.approx(4.0)
    assert r.gap_width == pytest.approx(3.0)
    assert r.exit_door[1] - r.exit_door[0] == pytest.approx(2.0)
    assert lay.obstacles == []
    assert lay.leader_spawn == (2.0, 6.0, 0.0)
    # seguidor a d_des = 0.90 m atrás
    lx, ly, _ = lay.leader_spawn
    fx, fy, _ = lay.follower_spawn
    assert math.hypot(lx - fx, ly - fy) == pytest.approx(0.90)
    # fase 1 não depende da seed
    assert generate_layout(1, 1, phase=1).to_json().replace('"seed": 1', '') == \
        lay.to_json().replace('"seed": 999', '')


def test_curriculo():
    assert curriculum(2, 0.5).gap_width == pytest.approx(2.5)
    assert curriculum(2, 0.5).door_width == pytest.approx(1.5)
    d = curriculum(3)
    assert (d.strength, d.gap_width, d.door_width) == (1.0, 2.0, 1.0)


@pytest.mark.parametrize("n", [1, 2, 3, 6])
def test_num_salas_e_encadeamento(n):
    lay = generate_layout(n, 7)
    assert len(lay.rooms) == n
    for a, b in zip(lay.rooms, lay.rooms[1:]):
        assert b.x0 == pytest.approx(a.x1)
        assert b.entry_door == a.exit_door
        assert b.mirrored != a.mirrored


def test_limites_da_fase3():
    cfg = GeneratorConfig()
    for s in range(200):
        lay = generate_layout(3, s, phase=3)
        for r in lay.rooms:
            assert cfg.size_min - 1e-9 <= r.width <= cfg.size_max + 1e-9
            f = r.inner_wall_y / r.height
            if r.mirrored:
                f = 1 - f
            # o recurso de viabilidade pode copiar a parede da sala anterior
            assert 0.30 <= f <= 0.70
            assert r.gap_width == pytest.approx(2.0)
            assert r.exit_door[1] - r.exit_door[0] == pytest.approx(1.0)


@pytest.mark.parametrize("phase", [1, 2, 3])
def test_sempre_ha_passagem(phase):
    for s in range(60):
        lay = generate_layout(3, s, phase=phase, progress=0.7)
        assert validate_layout(lay, res=0.05), f"seed {s} bloqueada"


def test_muitos_obstaculos_continua_passavel():
    for s in range(20):
        lay = generate_layout(2, s, phase=3, max_obstacles=8)
        assert validate_layout(lay)


def test_json_ida_e_volta():
    lay = generate_layout(4, 42)
    assert Layout.from_json(lay.to_json()).to_json() == lay.to_json()


def test_sala_e_colisao():
    lay = generate_layout(2, 3, phase=1)
    assert lay.room_index_at(1.0) == 0
    assert lay.room_index_at(lay.rooms[1].x0 + 0.1) == 1
    assert lay.room_index_at(lay.x_end + 1) == 2
    lx, ly, yaw = lay.leader_spawn
    assert lay.footprint_collision(lx, ly, yaw, 0.508, 0.497, 0.02) is None
    assert lay.footprint_collision(0.1, 6.0, 0.0, 0.508, 0.497, 0.02) == "wall"


def test_seed_de_avaliacao():
    assert [episode_seed(42, i) for i in range(3)] == [42, 43, 44]


def test_sdf_valido():
    ET.fromstring(layout_to_sdf(generate_layout(3, 5), "rooms_ep1"))
    root = ET.fromstring(p3at_sdf("leader"))
    names = {s.get("name") for s in root.iter("sensor")}
    assert "lidar" in names
    ray = root.find(".//sensor[@name='lidar']/lidar/scan/horizontal")
    assert int(ray.find("samples").text) == 21


# ------------------------------------------------------------- métricas
from p3at_rooms_sim.episode_metrics import EpisodeTracker, MetricParams, RunLogger  # noqa: E402
from p3at_rooms_sim.actions import ACTIONS, PHI  # noqa: E402


def _drive(waypoints, step=0.05):
    pts = []
    for (x0, y0), (x1, y1) in zip(waypoints, waypoints[1:]):
        n = max(int(math.hypot(x1 - x0, y1 - y0) / step), 1)
        yaw = math.atan2(y1 - y0, x1 - x0)
        pts += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, yaw) for i in range(n)]
    return pts


def test_metricas_sucesso_e_colisao(tmp_path):
    lay = generate_layout(2, 0, phase=1)
    r0, r1 = lay.rooms
    g0x, _ = r0.gap_center
    d0x, d0y = r0.exit_center
    g1x, _ = r1.gap_center
    d1x, d1y = r1.exit_center
    wps = [lay.leader_spawn[:2], (g0x, 6.0), (g0x, 2.0), (d0x - 0.8, d0y), (d0x + 0.8, d0y),
           (g1x, 2.0), (g1x, 6.0), (d1x - 0.8, d1y), (d1x + 0.8, d1y), lay.final_goal]
    path = _drive(wps)
    tr = EpisodeTracker(lay, 1, MetricParams())
    reason, lag = None, 18          # seguidor ~0.9 m atrás
    for i, p in enumerate(path):
        f = path[max(i - lag, 0)] if i >= lag else lay.follower_spawn
        reason = tr.step(i * 0.1, p, f)
        if reason:
            break
    assert reason == "success", (reason, tr.res)
    assert tr.res.rooms_completed == 2 and tr.res.room_reached == 2 and tr.res.gaps_passed == 2
    log = RunLogger(str(tmp_path), {})
    s = log.add(tr.res)
    assert s["success_rate"] == 100.0
    tr.write_trajectory(str(tmp_path / "t.csv"))

    tr2 = EpisodeTracker(lay, 2, MetricParams())
    out = None
    for i, p in enumerate(_drive([lay.leader_spawn[:2], (2.0, 8.0)])):
        out = tr2.step(i * 0.1, p, lay.follower_spawn)
        if out:
            break
    assert out == "collision" and tr2.res.collision_with == "wall"


def test_acoes_razao_aurea():
    assert len(ACTIONS) == 40
    assert ACTIONS[-1] == (0.5, 1.0)
    assert {v for v, _ in ACTIONS} == {0.0, 0.5 * PHI ** -3, 0.5 * PHI ** -2, 0.5 * PHI ** -1, 0.5}
