"""Nó episode_manager: gera o circuito de salas, reposiciona os robôs e mede o episódio.

Tópicos
  sub  /{leader}/odom, /{follower}/odom      nav_msgs/Odometry (ground truth, frame map)
  sub  /{leader}/cmd_vel, /{follower}/cmd_vel  (só para registrar na trajetória)
  pub  /rooms/layout          std_msgs/String  JSON do mapa (transient local)
  pub  /rooms/episode_status  std_msgs/String  JSON com o estado do episódio (2 Hz)
  pub  /rooms/episode_result  std_msgs/String  JSON ao fim de cada episódio
  pub  /{leader}/goal         geometry_msgs/PoseStamped  próximo marco (vão -> porta -> objetivo)
  pub  /rooms/final_goal      geometry_msgs/PoseStamped
Serviços
  /rooms/reset  std_srvs/Trigger   novo episódio (relê os parâmetros: dá para mudar
                                   num_salas/phase/seed com ``ros2 param set`` antes)
  /rooms/abort  std_srvs/Trigger   encerra o episódio atual (registrado como 'aborted')
"""
from __future__ import annotations

import json
import math
import os
import random
import threading
import time
from datetime import datetime

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .episode_metrics import EpisodeTracker, MetricParams, RunLogger
from .gz_client import GzError, GzWorld
from .layout_sdf import layout_to_sdf
from .room_generator import GeneratorConfig, episode_seed, generate_layout


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EpisodeManager(Node):
    def __init__(self):
        super().__init__("episode_manager")
        P = self.declare_parameter
        P("world_name", "rooms_world")
        P("leader_name", "leader")
        P("follower_name", "follower")
        # circuito
        P("num_salas", 3)
        P("seed", -1)                    # -1: aleatória; >=0: sequência reproduzível
        P("eval_mode", False)            # True: episódio i usa seed + i (mesmos mapas p/ todos os modelos)
        P("eval_episodes", 0)            # 0 = sem limite
        P("phase", 3)                    # currículo do artigo: 1, 2 ou 3
        P("phase_progress", 1.0)         # posição dentro da fase 2 (0..1)
        P("randomization_strength", -1.0)  # >=0 sobrescreve a fase
        P("gap_width", -1.0)
        P("door_width", -1.0)
        P("max_obstacles", -1)           # -1 = valor do gerador (3)
        P("room_size_min", 7.0)
        P("room_size_max", 9.0)
        # métricas
        P("goal_tolerance", 0.5)
        P("max_episode_time", 180.0)
        P("terminate_on_collision", True)
        P("collision_margin", 0.02)
        P("d_des", 0.90)
        P("d_safe", 0.65)
        # execução
        P("auto_reset", True)
        P("reset_delay", 1.0)
        P("pause_during_reset", True)
        P("spawn_z", 0.02)
        P("record_rate", 10.0)
        P("log_dir", os.path.expanduser("~/biblioteca_ws/logs/rooms"))
        P("run_name", "")

        g = self.get_parameter
        self.world = GzWorld(g("world_name").value)
        self.lname = g("leader_name").value
        self.fname = g("follower_name").value

        self.poses = {self.lname: None, self.fname: None}
        self.cmds = {self.lname: (0.0, 0.0), self.fname: (0.0, 0.0)}
        for n in (self.lname, self.fname):
            self.create_subscription(Odometry, f"/{n}/odom", lambda m, n=n: self._odom(n, m), 10)
            self.create_subscription(Twist, f"/{n}/cmd_vel", lambda m, n=n: self._cmd(n, m), 10)
        self.cmd_pubs = {n: self.create_publisher(Twist, f"/{n}/cmd_vel", 10)
                         for n in (self.lname, self.fname)}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_layout = self.create_publisher(String, "/rooms/layout", latched)
        self.pub_status = self.create_publisher(String, "/rooms/episode_status", 10)
        self.pub_result = self.create_publisher(String, "/rooms/episode_result", 10)
        self.pub_goal = self.create_publisher(PoseStamped, f"/{self.lname}/goal", latched)
        self.pub_final = self.create_publisher(PoseStamped, "/rooms/final_goal", latched)
        self.create_service(Trigger, "/rooms/reset", self._srv_reset)
        self.create_service(Trigger, "/rooms/abort", self._srv_abort)

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        run = g("run_name").value or ("eval" if g("eval_mode").value else "run")
        self.run_dir = os.path.join(os.path.expanduser(g("log_dir").value), f"{run}_{stamp}")
        self.logger_ = None

        self.state = "WAIT_ROBOTS"
        self.lock = threading.Lock()
        self.episode = 0
        self.layout = None
        self.tracker = None
        self.model_name = None
        self._seed_rng = None
        self._last_goal_idx = -1
        self._done_at = None
        self.create_timer(1.0 / g("record_rate").value, self._tick)
        self.create_timer(0.5, self._status)
        self.get_logger().info("aguardando /%s/odom e /%s/odom (robôs no Gazebo)..." % (self.lname, self.fname))

    # ------------------------------------------------------------ callbacks
    def _odom(self, name, msg: Odometry):
        p = msg.pose.pose
        self.poses[name] = (p.position.x, p.position.y, _yaw(p.orientation))

    def _cmd(self, name, msg: Twist):
        self.cmds[name] = (msg.linear.x, msg.angular.z)

    def _srv_reset(self, req, resp):
        if self.state in ("RESETTING", "WAIT_ROBOTS"):
            resp.success, resp.message = False, f"ocupado ({self.state})"
            return resp
        if self.tracker and not self.tracker.done:
            self._end_episode(self.tracker.abort("reset"))
        self._start_reset()
        resp.success, resp.message = True, f"reset do episódio {self.episode + 1} iniciado"
        return resp

    def _srv_abort(self, req, resp):
        if self.state != "RUNNING":
            resp.success, resp.message = False, f"nenhum episódio em andamento ({self.state})"
            return resp
        self._end_episode(self.tracker.abort("aborted"))
        resp.success, resp.message = True, "episódio encerrado"
        return resp

    # ---------------------------------------------------------------- reset
    def _next_seed(self) -> int:
        g = self.get_parameter
        base = g("seed").value
        if g("eval_mode").value:
            return episode_seed(42 if base < 0 else base, self.episode)
        if base >= 0:
            if self._seed_rng is None:
                self._seed_rng = random.Random(base)
            return self._seed_rng.randrange(2 ** 31)
        return random.SystemRandom().randrange(2 ** 31)

    def _start_reset(self):
        self.state = "RESETTING"
        threading.Thread(target=self._do_reset, daemon=True).start()

    def _stop_robots(self):
        for p in self.cmd_pubs.values():
            p.publish(Twist())

    def _do_reset(self):
        g = self.get_parameter
        try:
            if self.logger_ is None:
                self.logger_ = RunLogger(self.run_dir, self._meta())
                self.get_logger().info(f"logs em {self.run_dir}")
            self._stop_robots()
            seed = self._next_seed()
            cfg = GeneratorConfig.from_dict({"size_min": g("room_size_min").value,
                                             "size_max": g("room_size_max").value})
            lay = generate_layout(int(g("num_salas").value), seed, int(g("phase").value),
                                  g("phase_progress").value, g("randomization_strength").value,
                                  g("gap_width").value, g("door_width").value,
                                  int(g("max_obstacles").value), cfg)
            ep = self.episode + 1
            sdf_path = self.logger_.layout_path(ep, "sdf")
            name = f"rooms_ep{ep}"
            with open(sdf_path, "w") as f:
                f.write(layout_to_sdf(lay, name))
            with open(self.logger_.layout_path(ep, "json"), "w") as f:
                f.write(lay.to_json())

            pause = g("pause_during_reset").value
            if pause:
                self.world.pause(True)
            if self.model_name:
                try:
                    self.world.remove_model(self.model_name)
                except GzError as e:
                    self.get_logger().warn(str(e))
            # afasta os robôs antes de criar as paredes novas
            z = g("spawn_z").value
            self.world.set_pose(self.lname, -5.0, -3.0, z, 0.0)
            self.world.set_pose(self.fname, -6.5, -3.0, z, 0.0)
            self.world.spawn_file(sdf_path, name)
            self.model_name = name
            lx, ly, lyaw = lay.leader_spawn
            fx, fy, fyaw = lay.follower_spawn
            self.world.set_pose(self.lname, lx, ly, z, lyaw)
            self.world.set_pose(self.fname, fx, fy, z, fyaw)
            if pause:
                self.world.pause(False)
            self._stop_robots()
            # espera a odometria refletir o teletransporte
            t_end = time.time() + 10.0
            while time.time() < t_end:
                pl, pf = self.poses[self.lname], self.poses[self.fname]
                if (pl and pf and math.hypot(pl[0] - lx, pl[1] - ly) < 0.3
                        and math.hypot(pf[0] - fx, pf[1] - fy) < 0.3):
                    break
                time.sleep(0.05)
            else:
                self.get_logger().warn("odometria não confirmou o spawn em 10 s; seguindo mesmo assim")

            with self.lock:
                self.layout = lay
                self.episode = ep
                self.tracker = EpisodeTracker(lay, ep, self._metric_params())
                self._last_goal_idx = -1
                self.state = "RUNNING"
            self.pub_layout.publish(String(data=lay.to_json(indent=None)))
            self._publish_goal(self.pub_final, lay.final_goal)
            d = lay.difficulty
            self.get_logger().info(
                f"episódio {ep}: seed={seed} salas={lay.num_salas} fase={d.phase} força={d.strength:.2f} "
                f"vão={d.gap_width:.2f} porta={d.door_width:.2f} obstáculos={len(lay.obstacles)}")
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"falha no reset: {e}")
            try:
                self.world.pause(False)
            except GzError:
                pass
            self.state = "ERROR"

    # ---------------------------------------------------------------- laço
    def _tick(self):
        if self.state == "WAIT_ROBOTS":
            if all(self.poses.values()) and self.world.ready():
                self._start_reset()
            return
        if self.state == "DONE":
            if (self.get_parameter("auto_reset").value and self._done_at is not None
                    and time.time() - self._done_at >= self.get_parameter("reset_delay").value):
                if not self._eval_finished():
                    self._done_at = None
                    self._start_reset()
            return
        if self.state != "RUNNING":
            return
        with self.lock:
            t = self.get_clock().now().nanoseconds * 1e-9
            pl, pf = self.poses[self.lname], self.poses[self.fname]
            reason = self.tracker.step(t, pl, pf, self.cmds[self.lname], self.cmds[self.fname])
            self._update_goal()
        if reason:
            self._end_episode(reason)

    def _update_goal(self):
        """Próximo marco do líder: vão da sala atual -> porta -> ... -> objetivo final."""
        lay, tr = self.layout, self.tracker
        room = lay.room_index_at(tr.last[0][0])
        if room < 0:
            room = 0
        if room >= lay.num_salas:
            idx, pt = 2 * lay.num_salas, lay.final_goal
        elif not tr.gap_flags[room]:
            idx, pt = 2 * room, lay.rooms[room].gap_center
        else:
            idx, pt = 2 * room + 1, lay.rooms[room].exit_center
            if room == lay.num_salas - 1 and tr.last[0][0] > lay.x_end - 0.3:
                idx, pt = 2 * lay.num_salas, lay.final_goal
        if idx != self._last_goal_idx:
            self._last_goal_idx = idx
            self._publish_goal(self.pub_goal, pt)

    def _publish_goal(self, pub, pt):
        m = PoseStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = float(pt[0]), float(pt[1])
        m.pose.orientation.w = 1.0
        pub.publish(m)

    def _end_episode(self, reason):
        self._stop_robots()
        tr = self.tracker
        tr.write_trajectory(self.logger_.traj_path(tr.res.episode))
        summ = self.logger_.add(tr.res)
        r = tr.res
        self.pub_result.publish(String(data=json.dumps(r.__dict__)))
        self.get_logger().info(
            f"fim do episódio {r.episode}: {reason} | t={r.time:.1f}s sala={r.room_reached}/{r.num_salas} "
            f"colisões={r.collision_events} dist_final={r.final_dist:.2f} m | acumulado: "
            f"sucesso={summ['success_rate']:.1f}% colisão={summ['collision_rate']:.1f}% "
            f"({summ['episodes']} ep.)")
        self.state = "DONE"
        self._done_at = time.time()
        if self._eval_finished():
            self.get_logger().info(f"avaliação concluída: {json.dumps({k: v for k, v in summ.items() if k != 'meta'})}")
            self.get_logger().info(f"resumo em {os.path.join(self.run_dir, 'summary.json')}")

    def _eval_finished(self) -> bool:
        n = self.get_parameter("eval_episodes").value
        return n > 0 and self.episode >= n

    def _status(self):
        st = {"state": self.state, "episode": self.episode}
        if self.tracker and self.state in ("RUNNING", "DONE"):
            r = self.tracker.res
            st.update(time=round(r.time, 2), room=r.room_reached, num_salas=r.num_salas,
                      rooms_completed=r.rooms_completed, collisions=r.collision_events,
                      dist_goal=round(r.final_dist, 3), seed=r.seed, termination=r.termination)
        self.pub_status.publish(String(data=json.dumps(st)))

    def _metric_params(self) -> MetricParams:
        g = self.get_parameter
        return MetricParams(goal_tolerance=g("goal_tolerance").value,
                            max_episode_time=g("max_episode_time").value,
                            terminate_on_collision=g("terminate_on_collision").value,
                            collision_margin=g("collision_margin").value,
                            d_des=g("d_des").value, d_safe=g("d_safe").value)

    def _meta(self) -> dict:
        names = ["num_salas", "seed", "eval_mode", "eval_episodes", "phase", "phase_progress",
                 "randomization_strength", "gap_width", "door_width", "max_obstacles",
                 "room_size_min", "room_size_max", "goal_tolerance", "max_episode_time",
                 "terminate_on_collision", "collision_margin", "d_des", "d_safe"]
        return {n: self.get_parameter(n).value for n in names}


def main():
    rclpy.init()
    node = EpisodeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
