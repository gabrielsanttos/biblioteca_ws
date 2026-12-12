"""Sobe a simulação completa: Gazebo Harmonic (rooms_world) + 2 P3AT + ponte ROS 2 +
episode_manager (gera as salas e mede os episódios) [+ follower_pd opcional].

    ros2 launch p3at_rooms_sim rooms_sim.launch.py num_salas:=4 seed:=42 eval_mode:=true
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from p3at_rooms_sim.robot_sdf import P3ATParams, p3at_sdf

ARGS = {
    # nome: (padrão, descrição)
    "gui": ("true", "abre a interface do Gazebo (false = headless)"),
    "config": ("", "YAML de parâmetros do episode_manager (padrão: config/rooms.yaml)"),
    "num_salas": ("", "quantidade de salas por episódio"),
    "seed": ("", "-1 aleatória; >=0 reproduzível"),
    "eval_mode": ("", "true: episódio i usa seed+i (mesmos mapas p/ comparar modelos)"),
    "eval_episodes": ("", "nº de episódios da avaliação (0 = sem limite)"),
    "phase": ("", "fase do currículo do artigo (1, 2, 3)"),
    "phase_progress": ("", "progresso dentro da fase 2 (0..1)"),
    "max_obstacles": ("", "obstáculos internos por sala com randomização total"),
    "terminate_on_collision": ("", "encerra o episódio na 1ª colisão"),
    "max_episode_time": ("", "tempo máximo do episódio [s, tempo simulado]"),
    "log_dir": ("", "pasta dos logs"),
    "run_name": ("", "prefixo da pasta do run"),
    "follower": ("teleop", "teleop (comando pelo terminal) | pd (seguidor PD do artigo)"),
    "leader_name": ("leader", "nome/namespace do líder"),
    "follower_name": ("follower", "nome/namespace do seguidor"),
}
INT_PARAMS = {"num_salas", "seed", "eval_episodes", "phase", "max_obstacles"}
FLOAT_PARAMS = {"phase_progress", "max_episode_time"}
BOOL_PARAMS = {"eval_mode", "terminate_on_collision"}
STR_PARAMS = {"log_dir", "run_name"}


def _bridge_yaml(names):
    entries = [dict(ros_topic_name="/clock", gz_topic_name="/clock",
                    ros_type_name="rosgraph_msgs/msg/Clock", gz_type_name="gz.msgs.Clock",
                    direction="GZ_TO_ROS")]
    for n in names:
        entries += [
            dict(ros_topic_name=f"/{n}/cmd_vel", gz_topic_name=f"{n}/cmd_vel",
                 ros_type_name="geometry_msgs/msg/Twist", gz_type_name="gz.msgs.Twist",
                 direction="ROS_TO_GZ"),
            dict(ros_topic_name=f"/{n}/odom", gz_topic_name=f"{n}/odom",
                 ros_type_name="nav_msgs/msg/Odometry", gz_type_name="gz.msgs.Odometry",
                 direction="GZ_TO_ROS"),
            dict(ros_topic_name=f"/{n}/wheel_odom", gz_topic_name=f"{n}/wheel_odom",
                 ros_type_name="nav_msgs/msg/Odometry", gz_type_name="gz.msgs.Odometry",
                 direction="GZ_TO_ROS"),
            dict(ros_topic_name=f"/{n}/scan", gz_topic_name=f"{n}/scan",
                 ros_type_name="sensor_msgs/msg/LaserScan", gz_type_name="gz.msgs.LaserScan",
                 direction="GZ_TO_ROS"),
            dict(ros_topic_name="/tf", gz_topic_name=f"{n}/tf",
                 ros_type_name="tf2_msgs/msg/TFMessage", gz_type_name="gz.msgs.Pose_V",
                 direction="GZ_TO_ROS"),
            dict(ros_topic_name=f"/{n}/joint_states", gz_topic_name=f"{n}/joint_states",
                 ros_type_name="sensor_msgs/msg/JointState", gz_type_name="gz.msgs.Model",
                 direction="GZ_TO_ROS"),
        ]
    return entries


def _setup(context):
    share = get_package_share_directory("p3at_rooms_sim")
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    ln, fn = lc("leader_name"), lc("follower_name")
    gen_dir = os.path.join(tempfile.gettempdir(), "p3at_rooms_sim")
    os.makedirs(gen_dir, exist_ok=True)

    # SDF dos robôs (cores diferentes: líder azul, seguidor vermelho, como na Fig. 2)
    sdfs = {}
    for n, color in ((ln, "0.12 0.37 0.84 1"), (fn, "0.84 0.18 0.18 1")):
        sdfs[n] = os.path.join(gen_dir, f"{n}.sdf")
        with open(sdfs[n], "w") as f:
            f.write(p3at_sdf(n, P3ATParams(color=color)))
    bridge_cfg = os.path.join(gen_dir, "bridge.yaml")
    with open(bridge_cfg, "w") as f:
        yaml.safe_dump(_bridge_yaml([ln, fn]), f, sort_keys=False)

    world = os.path.join(share, "worlds", "rooms_world.sdf")
    gui = lc("gui").lower() in ("1", "true", "yes")
    gz_args = f"-r {world}" if gui else f"-r -s --headless-rendering {world}"
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items())]

    # robôs nascem fora das salas; o episode_manager os coloca no spawn do episódio
    for i, n in enumerate((ln, fn)):
        actions.append(Node(package="ros_gz_sim", executable="create", output="screen",
                            arguments=["-world", "rooms_world", "-file", sdfs[n], "-name", n,
                                       "-x", str(-5.0 - 1.5 * i), "-y", "-3.0", "-z", "0.05"]))
        actions.append(Node(package="tf2_ros", executable="static_transform_publisher",
                            name=f"{n}_lidar_tf",
                            arguments=["--x", "0.18", "--z", "0.20", "--frame-id", f"{n}/base_link",
                                       "--child-frame-id", f"{n}/lidar_link"],
                            parameters=[{"use_sim_time": True}]))

    actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="rooms_bridge",
                        output="screen", parameters=[{"config_file": bridge_cfg}]))

    cfg = lc("config") or os.path.join(share, "config", "rooms.yaml")
    overrides = {"use_sim_time": True, "leader_name": ln, "follower_name": fn}
    for k in ARGS:
        v = lc(k)
        if v == "" or (k not in INT_PARAMS | FLOAT_PARAMS | BOOL_PARAMS | STR_PARAMS):
            continue
        if k in INT_PARAMS:
            overrides[k] = int(v)
        elif k in FLOAT_PARAMS:
            overrides[k] = float(v)
        elif k in BOOL_PARAMS:
            overrides[k] = v.lower() in ("1", "true", "yes")
        else:
            overrides[k] = os.path.expanduser(v)
    actions.append(Node(package="p3at_rooms_sim", executable="episode_manager", output="screen",
                        parameters=[cfg, overrides]))

    if lc("follower") == "pd":
        actions.append(Node(package="p3at_rooms_sim", executable="follower_pd", output="screen",
                            parameters=[{"use_sim_time": True, "leader_name": ln, "follower_name": fn}]))
    return actions


def generate_launch_description():
    decl = [DeclareLaunchArgument(k, default_value=d, description=desc) for k, (d, desc) in ARGS.items()]
    return LaunchDescription(decl + [OpaqueFunction(function=_setup)])
