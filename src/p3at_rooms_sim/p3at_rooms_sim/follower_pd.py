"""Seguidor PD do artigo (Seção 3.5), opcional (``follower:=pd`` no launch).

Alvo virtual a d_des = 0.90 m atrás do líder; pose do líder recebida com atraso de
tau_delay = 4 passos (0.8 s com passo de 0.2 s).
    v_F = k_vp e_x + k_vd de_x/dt,  w_F = k_wp atan2(e_y, e_x) + k_wd de_theta/dt
com (k_vp, k_wp) = (0.8, 1.4), (k_vd, k_wd) = (0.1, 0.1) e |v_F| <= 0.45 m/s.
"""
from __future__ import annotations

import math
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class FollowerPD(Node):
    def __init__(self):
        super().__init__("follower_pd")
        P = self.declare_parameter
        P("leader_name", "leader")
        P("follower_name", "follower")
        P("d_des", 0.90)
        P("step", 0.2)
        P("delay_steps", 4)
        P("kv_p", 0.8)
        P("kw_p", 1.4)
        P("kv_d", 0.1)
        P("kw_d", 0.1)
        P("v_max", 0.45)
        P("w_max", 1.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        ln, fn = g("leader_name"), g("follower_name")
        self.leader = self.follower = None
        self.buf = deque(maxlen=int(g("delay_steps")) + 1)
        self.prev = None
        self.create_subscription(Odometry, f"/{ln}/odom", self._l, 10)
        self.create_subscription(Odometry, f"/{fn}/odom", self._f, 10)
        self.pub = self.create_publisher(Twist, f"/{fn}/cmd_vel", 10)
        self.create_timer(g("step"), self._step)

    def _l(self, m):
        p = m.pose.pose
        self.leader = (p.position.x, p.position.y, _yaw(p.orientation))

    def _f(self, m):
        p = m.pose.pose
        self.follower = (p.position.x, p.position.y, _yaw(p.orientation))

    def _step(self):
        if self.leader is None or self.follower is None:
            return
        self.buf.append(self.leader)
        lx, ly, lth = self.buf[0]                      # pose atrasada
        fx, fy, fth = self.follower
        d = self.g("d_des")
        tx, ty = lx - d * math.cos(lth), ly - d * math.sin(lth)
        dx, dy = tx - fx, ty - fy
        ex = math.cos(fth) * dx + math.sin(fth) * dy   # erro no corpo do seguidor
        ey = -math.sin(fth) * dx + math.cos(fth) * dy
        eth = _wrap(lth - fth)
        dt = self.g("step")
        dex, deth = (0.0, 0.0) if self.prev is None else ((ex - self.prev[0]) / dt, _wrap(eth - self.prev[1]) / dt)
        self.prev = (ex, eth)
        if math.hypot(ex, ey) < 0.03:
            v, w = 0.0, 0.0
        else:
            v = self.g("kv_p") * ex + self.g("kv_d") * dex
            w = self.g("kw_p") * math.atan2(ey, ex) + self.g("kw_d") * deth
        vmax, wmax = self.g("v_max"), self.g("w_max")
        t = Twist()
        t.linear.x = max(0.0, min(vmax, v))   # sem ré, como no artigo
        t.angular.z = max(-wmax, min(wmax, w))
        self.pub.publish(t)


def main():
    rclpy.init()
    n = FollowerPD()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.pub.publish(Twist())
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
