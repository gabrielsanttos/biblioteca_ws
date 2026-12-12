"""Teleop pelo teclado para os dois P3AT (rode num terminal próprio).

    ros2 run p3at_rooms_sim teleop                 # comanda o líder
    ros2 run p3at_rooms_sim teleop --ros-args -p robot:=follower
"""
from __future__ import annotations

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_srvs.srv import Trigger

from .actions import V_LEVELS, W_MAG

HELP = """
Teleop P3AT (salas encadeadas)        velocidades nos níveis da razão áurea
-------------------------------------------------------------------------
      u    i    o          i/,  frente / ré          k ou espaço: PARA
      j    k    l          j/l  gira esq / dir       u/o/m/.: curvas
      m    ,    .
  w / x : +/- nível de velocidade linear   (0.118, 0.191, 0.309, 0.5 m/s)
  e / c : +/- nível de velocidade angular  (0.236, 0.382, 0.618, 1.0 rad/s)
  1 líder   2 seguidor   3 ambos           r: reset do episódio   ?: ajuda
  Ctrl-C: sair
"""

MOVES = {"i": (1, 0), ",": (-1, 0), "j": (0, 1), "l": (0, -1), "u": (1, 1), "o": (1, -1),
         "m": (-1, -1), ".": (-1, 1), "k": (0, 0), " ": (0, 0)}


class Teleop(Node):
    def __init__(self):
        super().__init__("teleop_terminal")
        self.declare_parameter("robot", "leader")
        self.declare_parameter("leader_name", "leader")
        self.declare_parameter("follower_name", "follower")
        self.declare_parameter("rate", 10.0)
        ln, fn = self.get_parameter("leader_name").value, self.get_parameter("follower_name").value
        self.pubs = {ln: self.create_publisher(Twist, f"/{ln}/cmd_vel", 10),
                     fn: self.create_publisher(Twist, f"/{fn}/cmd_vel", 10)}
        self.names = [ln, fn]
        r = self.get_parameter("robot").value
        self.targets = self.names if r == "both" else [r]
        self.reset_cli = self.create_client(Trigger, "/rooms/reset")
        self.iv, self.iw = 2, 1           # 0.309 m/s, 0.382 rad/s
        self.dir = (0, 0)

    def twist(self) -> Twist:
        t = Twist()
        V = [v for v in V_LEVELS if v > 0]
        W = [w for w in W_MAG if w > 0]
        t.linear.x = self.dir[0] * V[self.iv]
        t.angular.z = self.dir[1] * W[self.iw]
        return t

    def publish(self, twist=None):
        twist = twist or self.twist()
        for n in self.targets:
            self.pubs[n].publish(twist)

    def stop_all(self):
        for p in self.pubs.values():
            p.publish(Twist())

    def status(self) -> str:
        t = self.twist()
        return (f"\r[{'+'.join(self.targets)}] v={t.linear.x:+.3f} m/s  w={t.angular.z:+.3f} rad/s"
                f"   (nível v={self.iv + 1}/4, w={self.iw + 1}/4)      ")

    def key(self, k: str) -> bool:
        if k in MOVES:
            self.dir = MOVES[k]
        elif k == "w":
            self.iv = min(self.iv + 1, 3)
        elif k == "x":
            self.iv = max(self.iv - 1, 0)
        elif k == "e":
            self.iw = min(self.iw + 1, 3)
        elif k == "c":
            self.iw = max(self.iw - 1, 0)
        elif k in "123":
            self.stop_all()
            self.dir = (0, 0)
            self.targets = {"1": [self.names[0]], "2": [self.names[1]], "3": self.names}[k]
        elif k == "r":
            self.dir = (0, 0)
            self.stop_all()
            if self.reset_cli.service_is_ready():
                self.reset_cli.call_async(Trigger.Request())
                sys.stdout.write("\r\nreset solicitado\r\n")
            else:
                sys.stdout.write("\r\n/rooms/reset indisponível (episode_manager rodando?)\r\n")
        elif k == "?":
            sys.stdout.write(HELP.replace("\n", "\r\n"))
        elif k == "\x03":
            return False
        return True


def main():
    rclpy.init()
    node = Teleop()
    if not sys.stdin.isatty():
        print("o teleop precisa de um terminal interativo (rode com 'ros2 run', não pelo launch)")
        return
    settings = termios.tcgetattr(sys.stdin)
    print(HELP)
    period = 1.0 / node.get_parameter("rate").value
    try:
        tty.setraw(sys.stdin.fileno())
        running = True
        while running and rclpy.ok():
            r, _, _ = select.select([sys.stdin], [], [], period)
            if r:
                running = node.key(sys.stdin.read(1))
            node.publish()
            rclpy.spin_once(node, timeout_sec=0.0)
            sys.stdout.write(node.status())
            sys.stdout.flush()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.stop_all()
        print()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
