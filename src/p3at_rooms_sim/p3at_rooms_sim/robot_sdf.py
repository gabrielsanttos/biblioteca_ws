"""SDF do Pioneer 3-AT para o Gazebo Harmonic (gz-sim 8).

O Fuel tem o modelo "OpenRobotics/Pioneer 3AT", mas ele é do formato antigo
(model-1_3/1_4.sdf, só malhas de chassi e roda), sem plugins de acionamento nem
sensores do gz-sim. Por isso o robô é descrito aqui com primitivas e as medidas do
datasheet do P3AT (508 x 497 x 277 mm, 12 kg, rodas de ~0.22 m de diâmetro),
com os sensores e limites do artigo:

* LiDAR 2D: 21 feixes em [-60°, +60°], alcance 3.0 m (observação l1..l21);
* acionamento skid-steer (4 rodas) pelo DiffDrive, |v| <= 0.5 m/s, |w| <= 1.0 rad/s
  (limites do conjunto de ações da razão áurea);
* odometria "ground truth" no frame ``map`` (OdometryPublisher), no mesmo contrato
  do PIBIC: ``/{robô}/odom`` com corpo ``{robô}/base_link``.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class P3ATParams:
    length: float = 0.508
    width: float = 0.497
    body_height: float = 0.18
    mass: float = 12.0
    wheel_radius: float = 0.110
    wheel_width: float = 0.095
    wheel_x: float = 0.134          # meia distância entre eixos
    wheel_y: float = 0.197          # meia bitola
    # bitola efetiva usada pelo DiffDrive: no skid-steer as rodas escorregam ao girar,
    # então a rotação real é menor que a comandada com a bitola geométrica. Calibre
    # medindo a guinada real para w = 1 rad/s (ver README).
    skid_track_factor: float = 1.5
    max_v: float = 0.5
    max_w: float = 1.0
    max_lin_acc: float = 1.0
    max_ang_acc: float = 2.0
    lidar_samples: int = 21
    lidar_fov_deg: float = 120.0
    lidar_range: float = 3.0
    lidar_min_range: float = 0.08
    lidar_rate: float = 10.0
    lidar_noise_std: float = 0.01
    odom_rate: float = 50.0
    color: str = "0.75 0.10 0.10 1"


def _box_inertia(m, x, y, z):
    return (m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12)


def p3at_sdf(name: str, p: P3ATParams = None) -> str:
    p = p or P3ATParams()
    ixx, iyy, izz = _box_inertia(p.mass - 2.0, p.length, p.width * 0.8, p.body_height)
    wm = 0.5
    wi_xx = wm * (3 * p.wheel_radius ** 2 + p.wheel_width ** 2) / 12
    wi_yy = wm * p.wheel_radius ** 2 / 2
    body_w = 2 * p.wheel_y - p.wheel_width - 0.01   # chassi entre as rodas
    z_body = 0.06                                    # centro do chassi acima do eixo
    half_fov = 0.5 * p.lidar_fov_deg * 3.141592653589793 / 180.0
    track = 2 * p.wheel_y * p.skid_track_factor

    wheels = ""
    for wn, (sx, sy) in {"front_left": (1, 1), "rear_left": (-1, 1),
                         "front_right": (1, -1), "rear_right": (-1, -1)}.items():
        x, y = sx * p.wheel_x, sy * p.wheel_y
        wheels += f"""
    <link name="{wn}_wheel">
      <pose relative_to="base_link">{x} {y} 0 -1.5707963 0 0</pose>
      <inertial><mass>{wm}</mass>
        <inertia><ixx>{wi_xx:.5f}</ixx><iyy>{wi_xx:.5f}</iyy><izz>{wi_yy:.5f}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="c">
        <geometry><cylinder><radius>{p.wheel_radius}</radius><length>{p.wheel_width}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>0.6</mu2></ode></friction></surface>
      </collision>
      <visual name="v">
        <geometry><cylinder><radius>{p.wheel_radius}</radius><length>{p.wheel_width}</length></cylinder></geometry>
        <material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.08 0.08 0.08 1</diffuse></material>
      </visual>
    </link>
    <joint name="{wn}_joint" type="revolute">
      <parent>base_link</parent><child>{wn}_wheel</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
    </joint>"""

    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <link name="base_link">
      <pose>0 0 {p.wheel_radius} 0 0 0</pose>
      <inertial><pose>0 0 {z_body} 0 0 0</pose><mass>{p.mass - 2.0}</mass>
        <inertia><ixx>{ixx:.4f}</ixx><iyy>{iyy:.4f}</iyy><izz>{izz:.4f}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="chassis_c">
        <pose>0 0 {z_body} 0 0 0</pose>
        <geometry><box><size>{p.length} {body_w:.3f} {p.body_height}</size></box></geometry>
      </collision>
      <visual name="chassis_v">
        <pose>0 0 {z_body} 0 0 0</pose>
        <geometry><box><size>{p.length - 0.04} {body_w:.3f} {p.body_height}</size></box></geometry>
        <material><ambient>{p.color}</ambient><diffuse>{p.color}</diffuse></material>
      </visual>
      <visual name="top_plate_v">
        <pose>0 0 {z_body + p.body_height / 2 + 0.005} 0 0 0</pose>
        <geometry><box><size>{p.length} {p.width - 0.12:.3f} 0.01</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <visual name="front_bumper_v">
        <pose>{p.length / 2 - 0.01} 0 {z_body - 0.03} 0 0 0</pose>
        <geometry><box><size>0.03 {body_w:.3f} 0.08</size></box></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <visual name="lidar_v">
        <pose>0.18 0 {z_body + p.body_height / 2 + 0.04} 0 0 0</pose>
        <geometry><cylinder><radius>0.035</radius><length>0.06</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
      <sensor name="lidar" type="gpu_lidar">
        <pose>0.18 0 {z_body + p.body_height / 2 + 0.05} 0 0 0</pose>
        <topic>{name}/scan</topic>
        <gz_frame_id>{name}/lidar_link</gz_frame_id>
        <update_rate>{p.lidar_rate}</update_rate>
        <always_on>1</always_on>
        <visualize>true</visualize>
        <lidar>
          <scan><horizontal>
            <samples>{p.lidar_samples}</samples><resolution>1</resolution>
            <min_angle>{-half_fov:.6f}</min_angle><max_angle>{half_fov:.6f}</max_angle>
          </horizontal></scan>
          <range><min>{p.lidar_min_range}</min><max>{p.lidar_range}</max><resolution>0.01</resolution></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>{p.lidar_noise_std}</stddev></noise>
        </lidar>
      </sensor>
    </link>
{wheels}
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>front_left_joint</left_joint>
      <left_joint>rear_left_joint</left_joint>
      <right_joint>front_right_joint</right_joint>
      <right_joint>rear_right_joint</right_joint>
      <wheel_separation>{track:.4f}</wheel_separation>
      <wheel_radius>{p.wheel_radius}</wheel_radius>
      <max_linear_velocity>{p.max_v}</max_linear_velocity>
      <min_linear_velocity>{-p.max_v}</min_linear_velocity>
      <max_angular_velocity>{p.max_w}</max_angular_velocity>
      <min_angular_velocity>{-p.max_w}</min_angular_velocity>
      <max_linear_acceleration>{p.max_lin_acc}</max_linear_acceleration>
      <min_linear_acceleration>{-p.max_lin_acc}</min_linear_acceleration>
      <max_angular_acceleration>{p.max_ang_acc}</max_angular_acceleration>
      <min_angular_acceleration>{-p.max_ang_acc}</min_angular_acceleration>
      <topic>{name}/cmd_vel</topic>
      <odom_topic>{name}/wheel_odom</odom_topic>
      <tf_topic>{name}/wheel_tf</tf_topic>
      <frame_id>{name}/odom</frame_id>
      <child_frame_id>{name}/base_link</child_frame_id>
      <odom_publish_frequency>20</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>map</odom_frame>
      <robot_base_frame>{name}/base_link</robot_base_frame>
      <odom_topic>{name}/odom</odom_topic>
      <tf_topic>{name}/tf</tf_topic>
      <odom_publish_frequency>{p.odom_rate}</odom_publish_frequency>
      <dimensions>2</dimensions>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>{name}/joint_states</topic>
    </plugin>
  </model>
</sdf>
"""


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Imprime/grava o SDF do P3AT")
    ap.add_argument("name")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    s = p3at_sdf(a.name)
    if a.out:
        with open(a.out, "w") as f:
            f.write(s)
    else:
        print(s)


if __name__ == "__main__":
    main()
