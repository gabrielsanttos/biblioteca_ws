"""Espaço de ações discreto da razão áurea (Seção 3.2 do artigo): K = 40 pares (v, w).

v in {0, 0.5 phi^-3, 0.5 phi^-2, 0.5 phi^-1, 0.5} m/s
w in {+-phi^-3, +-phi^-2, +-phi^-1, +-1.0} rad/s
"""
PHI = (1.0 + 5.0 ** 0.5) / 2.0

V_LEVELS = [0.0, 0.5 * PHI ** -3, 0.5 * PHI ** -2, 0.5 * PHI ** -1, 0.5]
W_LEVELS = [-1.0, -PHI ** -1, -PHI ** -2, -PHI ** -3, PHI ** -3, PHI ** -2, PHI ** -1, 1.0]
ACTIONS = [(v, w) for v in V_LEVELS for w in W_LEVELS]   # índice = 8 * i_v + i_w

# níveis positivos usados pelo teleop (com o zero)
W_MAG = [0.0, PHI ** -3, PHI ** -2, PHI ** -1, 1.0]


def action(k: int):
    if not 0 <= k < len(ACTIONS):
        raise ValueError(f"ação deve estar em 0..{len(ACTIONS) - 1}")
    return ACTIONS[k]


def table() -> str:
    lines = ["idx   v [m/s]   w [rad/s]"]
    for k, (v, w) in enumerate(ACTIONS):
        lines.append(f"{k:3d}   {v:7.4f}   {w:+8.4f}")
    return "\n".join(lines)
