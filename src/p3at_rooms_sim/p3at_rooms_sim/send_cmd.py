"""Envia um comando de velocidade por um tempo fixo (útil em scripts e testes).

    ros2 run p3at_rooms_sim send_cmd --robot leader --v 0.3 --w 0.0 --duration 3
    ros2 run p3at_rooms_sim send_cmd --robot both --action 37 --duration 2   # ação da razão áurea
    ros2 run p3at_rooms_sim send_cmd --list-actions
"""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.utilities import remove_ros_args

from .actions import action, table


def main(argv=None):
    argv = remove_ros_args(sys.argv if argv is None else argv)[1:]
    ap = argparse.ArgumentParser(description="Comando de velocidade temporizado para os P3AT")
    ap.add_argument("--robot", default="leader", help="leader | follower | both | <nome>")
    ap.add_argument("--v", type=float, default=0.0, help="velocidade linear [m/s]")
    ap.add_argument("--w", type=float, default=0.0, help="velocidade angular [rad/s]")
    ap.add_argument("--action", type=int, help="índice 0..39 do espaço de ações da razão áurea")
    ap.add_argument("--duration", type=float, default=2.0, help="segundos (relógio de parede)")
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--list-actions", action="store_true")
    a = ap.parse_args(argv)
    if a.list_actions:
        print(table())
        return
    v, w = action(a.action) if a.action is not None else (a.v, a.w)
    names = ["leader", "follower"] if a.robot == "both" else [a.robot]

    rclpy.init()
    node = rclpy.create_node("send_cmd")
    pubs = [node.create_publisher(Twist, f"/{n}/cmd_vel", 10) for n in names]
    t = Twist()
    t.linear.x, t.angular.z = float(v), float(w)
    time.sleep(0.3)  # descoberta DDS
    end = time.time() + a.duration
    print(f"{'+'.join(names)}: v={v:.4f} m/s w={w:+.4f} rad/s por {a.duration:.1f} s")
    try:
        while time.time() < end:
            for p in pubs:
                p.publish(t)
            time.sleep(1.0 / a.rate)
    except KeyboardInterrupt:
        pass
    for _ in range(3):
        for p in pubs:
            p.publish(Twist())
        time.sleep(0.05)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
