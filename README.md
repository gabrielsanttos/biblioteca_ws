# Salas encadeadas com dois Pioneer 3-AT (Gazebo Harmonic + ROS 2 Jazzy)

Este pacote leva para o Gazebo a sala da Figure 2 do artigo *Hybrid Reinforcement Learning Architecture with Geometric Curriculum Learning*, numa versão modular. O líder (**leader**) e o seguidor (**follower**), dois P3AT, saem da Sala 1, passam pelo vão da parede interna, cruzam a porta e entram direto na Sala 2. Isso se repete até o objetivo final, depois da última sala.

- `num_salas` define quantas salas cada episódio tem.
- A cada reset, cada sala muda por conta própria: tamanho, posição do vão, posição da porta, altura da parede interna, obstáculos e spawn. A passagem livre é sempre garantida.
- O currículo do artigo continua o mesmo: fase 1 fixa, fase 2 interpolada e fase 3 com randomização total. Vão, porta, LiDAR (21 feixes, ±60°, 3 m), d_des = 0,90 m e d_safe = 0,65 m seguem o artigo.
- No modo de avaliação, a seed é fixa e o episódio i usa a seed `seed + i`. Assim, todos os modelos são testados nos mesmos mapas.
- Cada episódio registra sucesso, colisões, tempo, sala alcançada, distância final e trajetória.

Os detalhes de projeto estão em [`CLAUDE.md`](CLAUDE.md).

## Pré-requisitos

| Dependência | Observação |
|---|---|
| ROS 2 Jazzy | em `/opt/ros/jazzy` |
| Gazebo Harmonic | `gz sim` 8.x |
| ros_gz | `sudo apt install ros-jazzy-ros-gz` (ros_gz_sim, ros_gz_bridge) |

O pacote usa só a biblioteca padrão do Python e o `python3-yaml`.

## Estrutura

```
biblioteca_ws/
├── scripts/sim_rooms.sh          sobe tudo (compila, Gazebo, 2 P3AT, ponte, episode_manager)
├── CLAUDE.md                     contexto e decisões
└── src/p3at_rooms_sim/
    ├── p3at_rooms_sim/
    │   ├── room_generator.py     gerador procedural das salas (sem ROS)
    │   ├── layout_sdf.py         layout → SDF estático
    │   ├── robot_sdf.py          SDF do P3AT (DiffDrive 4 rodas, LiDAR, odometria ground truth)
    │   ├── episode_metrics.py    métricas e logs (sem ROS)
    │   ├── episode_manager.py    nó: reset, troca de mapa, métricas
    │   ├── teleop_terminal.py    nó: teclado
    │   ├── send_cmd.py           nó: comando temporizado / ação 0..39
    │   ├── follower_pd.py        nó: seguidor PD do artigo (opcional)
    │   ├── actions.py            40 ações da razão áurea
    │   ├── gz_client.py          create/remove/set_pose/pause via `gz service`
    │   └── preview.py            vista de cima em SVG
    ├── launch/rooms_sim.launch.py
    ├── worlds/rooms_world.sdf
    ├── config/rooms.yaml         parâmetros do episode_manager
    └── test/                     testes do gerador e das métricas
```

## Como rodar

### 1. Simulação (Terminal 1)

```bash
~/biblioteca_ws/scripts/sim_rooms.sh
```

O script compila o pacote, abre o Gazebo com os dois P3AT e inicia o `episode_manager`. O manager espera os robôs aparecerem, gera o primeiro circuito, que tem 3 salas na fase 3 por padrão, e posiciona líder e seguidor.

Para passar opções, use variáveis de ambiente ou argumentos `CHAVE=valor`. Argumentos no formato `nome:=valor` vão direto para o launch.

| Opção | Padrão | Efeito |
|---|---|---|
| `HEADLESS=1` | 0 | sem interface gráfica |
| `NUM_SALAS=5` | 3 | salas por episódio |
| `SEED=123` | -1 | -1 = aleatória; ≥ 0 = sequência reproduzível |
| `EVAL=1` | 0 | modo avaliação: episódio i usa `SEED + i` (SEED padrão 42) |
| `EVAL_EPISODES=50` | 0 | encerra a avaliação depois de N episódios (0 = sem limite) |
| `PHASE=1\|2\|3` | 3 | fase do currículo; `PHASE_PROGRESS=0.5` posiciona dentro da fase 2 |
| `FOLLOWER=pd` | teleop | o seguidor usa o controlador PD do artigo |
| `TELEOP=1` | 0 | abre o teleop do líder num terminal novo |
| `BUILD=0` | 1 | não recompila |

Exemplos:

```bash
scripts/sim_rooms.sh NUM_SALAS=2 PHASE=1                    # circuito curto, geometria fixa do artigo
scripts/sim_rooms.sh NUM_SALAS=6 EVAL=1 SEED=42 EVAL_EPISODES=100 HEADLESS=1
scripts/sim_rooms.sh FOLLOWER=pd TELEOP=1                    # você guia o líder, o seguidor é o PD
scripts/sim_rooms.sh max_obstacles:=5 terminate_on_collision:=false max_episode_time:=300
```

Sem o script:

```bash
cd ~/biblioteca_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select p3at_rooms_sim && source install/setup.bash
ros2 launch p3at_rooms_sim rooms_sim.launch.py num_salas:=4 seed:=42 eval_mode:=true gui:=true
```

### 2. Comandar os robôs pelo terminal (Terminal 2)

Rode `source /opt/ros/jazzy/setup.bash && source ~/biblioteca_ws/install/setup.bash` em todos os terminais.

**Teclado:**

```bash
ros2 run p3at_rooms_sim teleop                                  # líder
ros2 run p3at_rooms_sim teleop --ros-args -p robot:=follower    # seguidor (ou robot:=both)
```

```
  u i o      i/, frente/ré   j/l gira   u o m . curvas   k ou espaço: para
  j k l      w/x nível de v (0.118, 0.191, 0.309, 0.5 m/s)
  m , .      e/c nível de ω (0.236, 0.382, 0.618, 1.0 rad/s)
             1 líder  2 seguidor  3 ambos   r reset do episódio   ? ajuda
```

**Comando temporizado** (útil em scripts):

```bash
ros2 run p3at_rooms_sim send_cmd --robot leader --v 0.3 --w 0.0 --duration 3
ros2 run p3at_rooms_sim send_cmd --robot both --action 32 --duration 2      # ação 32 = (0.5, -1.0)
ros2 run p3at_rooms_sim send_cmd --list-actions                             # tabela das 40 ações
```

**Direto pelo ROS 2:**

```bash
ros2 topic pub -r 10 /leader/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.2}}"
```

### 3. Episódios

```bash
ros2 service call /rooms/reset std_srvs/srv/Trigger          # novo mapa (encerra o atual como 'reset')
ros2 service call /rooms/abort std_srvs/srv/Trigger          # encerra sem novo mapa
ros2 param set /episode_manager num_salas 6                  # vale a partir do próximo reset
ros2 param set /episode_manager phase 2
ros2 param set /episode_manager phase_progress 0.4
ros2 topic echo /rooms/episode_status                        # estado, sala, tempo, colisões (2 Hz)
ros2 topic echo /leader/goal                                 # próximo marco: vão → porta → objetivo
```

Um episódio termina com:

- **sucesso:** o líder chega a menos de `goal_tolerance` (0,5 m) do objetivo final;
- **colisão:** a pegada de um robô encosta em parede ou obstáculo, ou os dois robôs ficam a menos de 0,55 m entre centros. Isso só encerra o episódio com `terminate_on_collision: true`; com `false` a colisão é só contada;
- **timeout:** passou de `max_episode_time` (180 s simulados).

Com `auto_reset: true`, o próximo mapa é gerado 1 s depois.

> Durante o teleop manual, `terminate_on_collision:=false` evita perder o episódio por um encostão.

### 4. Logs e métricas

Cada execução cria `~/biblioteca_ws/logs/rooms/<run|eval>_<data>/`:

| Arquivo | Conteúdo |
|---|---|
| `run_config.json` | parâmetros do run |
| `episodes.csv` | uma linha por episódio: seed, success, collision, collision_events, collision_with, termination, time, room_reached, rooms_completed, gaps_passed, final_dist, comprimento das trajetórias, erro de formação, tempo abaixo de d_safe |
| `summary.json` | taxas de sucesso, colisão e timeout, tempo médio ± desvio dos sucessos, distância final ± desvio, sala alcançada (média e histograma), erro de formação |
| `trajectories/ep_XXXX.csv` | poses e comandos dos dois robôs a 10 Hz, sala, d_pair, distância ao objetivo, folga |
| `layouts/ep_XXXX.json/.sdf` | o mapa exato do episódio |

O log do launch fica em `logs/sim/`.

**Comparar modelos nos mesmos mapas:** rode cada modelo com `EVAL=1 SEED=42 EVAL_EPISODES=N` e o mesmo `NUM_SALAS`/`PHASE`, depois compare os `summary.json`. Para testar generalização, treine com `NUM_SALAS=2` e avalie com `NUM_SALAS=6`.

### 5. Ver os mapas sem abrir o Gazebo

```bash
ros2 run p3at_rooms_sim preview_rooms --num-salas 4 --seed 42 --episodes 3 --out /tmp/mapas
ros2 run p3at_rooms_sim preview_rooms --layout logs/rooms/<run>/layouts/ep_0001.json \
    --trajectory logs/rooms/<run>/trajectories/ep_0001.csv --out /tmp/ep1      # mapa + trajetória
```

O SVG mostra as salas, as paredes, os obstáculos, o vão (amarelo), a porta (azul), o spawn de L e F e o objetivo (★).

### 6. Testes (não precisam do simulador)

```bash
cd ~/biblioteca_ws/src/p3at_rooms_sim && PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q test/
```

Os testes cobrem: determinismo por seed, geometria fixa da fase 1 igual à do artigo, limites da fase 3, encadeamento das portas, passagem livre (BFS) nas 3 fases, ida e volta do JSON, validade dos SDFs, métricas de sucesso e colisão, e as 40 ações.

## Problemas comuns

- **O robô gira menos que o comandado.** O P3AT é skid-steer, então as rodas escorregam na curva. Comande ω = 1 rad/s por 5 s e meça a guinada em `/leader/odom`. Depois ajuste `skid_track_factor` (padrão 1,5) ou `mu2` em `robot_sdf.py` e recompile.
- **`/leader/scan` vazio no modo headless.** O `gpu_lidar` precisa de renderização. Com `HEADLESS=1` o Gazebo usa `--headless-rendering` (EGL). Confira o driver da GPU ou rode com a interface gráfica.
- **O reset fica preso em "aguardando /leader/odom".** Confira `ros2 topic list | grep odom` e `gz service -l | grep rooms_world`. O `episode_manager` só começa quando os dois robôs existem e o serviço `/world/rooms_world/create` responde.
- **`falha no reset`.** O nó chama `gz service`. O comando `gz` precisa estar no PATH, o que acontece depois de `source /opt/ros/jazzy/setup.bash`.
