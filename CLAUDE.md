# Salas encadeadas com 2 P3AT (Gazebo Harmonic): contexto

> **Leia este arquivo no início de cada sessão.** Ao final, atualize **§7 Estado atual** e **§8 Log de sessões**.

## 1. Resumo

Ambiente 3D no Gazebo Harmonic que reproduz a sala da **Figure 2** do artigo *Hybrid Reinforcement Learning Architecture with Geometric Curriculum Learning for Non-Holonomic Leader-Follower Navigation* (SEMISH 2026), agora **modular e encadeado**: o líder começa na Sala 1, passa pelo vão da parede interna, sai pela porta e entra direto na Sala 2, e assim por diante até o objetivo final. São dois **Pioneer 3-AT** (líder `leader` e seguidor `follower`).

Objetivo: treinar a política do artigo (Dueling DDQN + PER + Frame Stacking + ações da razão áurea) em circuitos curtos e testar a generalização em sequências maiores, com mapas reproduzíveis na avaliação. **Hoje os robôs são comandados pelo terminal**; o agente do artigo entra depois (§6).

## 2. Decisões técnicas

| Item | Decisão |
|---|---|
| ROS 2 / simulador | **Jazzy** + **Gazebo Harmonic** (gz sim 8), iguais ao PIBIC (`~/PIBIC/CLAUDE.md`) |
| Pacote | `src/p3at_rooms_sim` (ament_python). O gerador, as métricas e o SDF são Python puro, testáveis sem ROS |
| Modelo do P3AT | O Fuel tem `OpenRobotics/Pioneer 3AT`, mas no formato antigo (`model-1_3/1_4.sdf`, só malhas de chassi e roda), sem plugins nem sensores do gz-sim. **Decisão:** SDF próprio com primitivas e as medidas do datasheet (`robot_sdf.py`): 0,508 × 0,497 m, 12 kg, roda de r = 0,11 m, bitola 0,394 m, skid-steer pelo `DiffDrive` com 4 juntas |
| Sensores (artigo) | LiDAR 2D `gpu_lidar` com **21 feixes em ±60°, alcance 3,0 m**, 10 Hz, ruído σ = 1 cm (observação l1..l21) |
| Limites (artigo) | \|v\| ≤ 0,5 m/s, \|ω\| ≤ 1,0 rad/s (extremos das ações da razão áurea); aceleração limitada (1,0 m/s², 2,0 rad/s²) para haver inércia |
| Interface de agente | Mesmo contrato do PIBIC: `/{robô}/odom` (nav_msgs/Odometry, frame `map`, corpo `{robô}/base_link`) = *ground truth* do `OdometryPublisher`; TF `map → {robô}/base_link` em `/tf`. A odometria das rodas fica em `/{robô}/wheel_odom` |
| Troca de mapa | O mundo base (`worlds/rooms_world.sdf`) só tem chão e luz. A cada reset o `episode_manager` gera um SDF estático (`rooms_ep{N}`), remove o anterior e cria o novo pela CLI `gz service` (`/world/rooms_world/create`, `remove`, `set_pose`, `control`). Não depende das pontes de serviço do ros_gz |
| Colisão (métrica) | Geométrica: a pegada retangular do P3AT (amostrada no perímetro) contra paredes e obstáculos do layout, com folga `collision_margin` = 2 cm, e líder–seguidor a menos de 0,55 m entre centros. O `d_coll` = 0,50 m do artigo era de um robô pontual em 2D; num P3AT de 0,5 m ele impediria passar por uma porta de 1,0 m |
| Tempo | Tempo simulado (`/clock`). O mundo fica pausado durante o reset |

## 3. Geometria e randomização (por sala)

Valores do artigo (Fig. 2, Seção 4, Tabela 2) e extensões deste ambiente:

| Item | Fase 1 | Fase 2 (progresso p) | Fase 3 | Origem |
|---|---|---|---|---|
| Força da randomização | 0 | p | 1 | artigo |
| Vão da parede interna | 3,0 m | 3,0 → 2,0 | 2,0 m | artigo |
| Porta de saída | 2,0 m | 2,0 → 1,0 | 1,0 m | artigo |
| Altura da parede interna | 4,0 m | interp. | [3,5; 5,0] m × H/8 | artigo |
| Posição do vão e da porta | vão encostado na parede direita; porta centrada a 1,25 m do piso | interp. | aleatória na faixa válida | artigo |
| Tamanho da sala (L × A) | 8 × 8 m | interp. | [7; 9] m cada lado | **extensão** |
| Obstáculos internos (caixa, cilindro, parede curta) | 0 | até round(3p) | 0..3 | **extensão** |
| Spawn do líder | (2,0; H−2,0), yaw 0 | interp. | x ∈ [1; 0,6L], y na zona de entrada, yaw ∈ ±60° | artigo + extensão |
| Seguidor | 0,90 m atrás do líder (d_des) | | | artigo |
| Objetivo final | 1,5 m além da última porta | | 1,0–2,0 m, ±0,3 m lateral | artigo + extensão |

Cada valor sorteado é `lerp(nominal, aleatório, força)`, então a Fase 1 é a geometria fixa do artigo, qualquer que seja a seed.

**Encadeamento:** a sala k+1 começa em `x = x0_k + L_k`; a parede direita da sala k é a esquerda da k+1, e a porta é a mesma. As salas ímpares são espelhadas em y: nas pares a entrada fica em cima da parede interna e a saída embaixo, nas ímpares o contrário. Assim todo módulo tem a sequência *zona de entrada → vão → porta*. A porta entre duas salas precisa ficar do lado de saída das duas paredes internas; se as alturas sorteadas não deixam espaço, a sala seguinte é sorteada de novo (até 30 vezes) e, no último caso, copia a altura da parede interna da anterior.

**Passagem garantida:** cada obstáculo só entra se (a) ficar fora das zonas de exclusão (1,2 m do spawn, 1,3 m das portas, vão + 0,8 m) e (b) uma BFS numa grade de 5 cm, inflada pelo raio do P3AT + folga (0,38 m), ainda ligar entrada → vão → porta. Os testes conferem a passagem do spawn ao objetivo nas 3 fases.

**Reprodutibilidade:** toda a aleatoriedade usa `random.Random("{seed}:{tag}:{k}")` (hash estável entre máquinas). No modo de avaliação o episódio i usa a seed `seed + i`, então modelos diferentes veem exatamente os mesmos mapas. O layout de cada episódio (JSON + SDF) fica salvo no log.

## 4. Nós, tópicos e serviços

| Nó | Função |
|---|---|
| `episode_manager` | Gera o circuito, troca as salas no Gazebo, posiciona os robôs, mede e registra o episódio, reset automático |
| `teleop` | Teclado → `/{robô}/cmd_vel` (níveis de v e ω da razão áurea; 1/2/3 escolhe líder/seguidor/ambos; `r` reseta) |
| `send_cmd` | Comando temporizado pelo terminal (`--v --w --duration` ou `--action 0..39`) |
| `follower_pd` | Seguidor PD do artigo (Seção 3.5), opcional (`FOLLOWER=pd`) |
| `preview_rooms` | SVG de cima dos mapas (por seed) ou de um episódio salvo com a trajetória |

| Tópico / serviço | Tipo | Observação |
|---|---|---|
| `/{robô}/cmd_vel` | geometry_msgs/Twist | ROS → Gazebo |
| `/{robô}/odom` | nav_msgs/Odometry | *ground truth*, frame `map`, 50 Hz |
| `/{robô}/wheel_odom` | nav_msgs/Odometry | odometria das rodas (desvia no skid-steer) |
| `/{robô}/scan` | sensor_msgs/LaserScan | 21 feixes, ±60°, 3 m, frame `{robô}/lidar_link` |
| `/{robô}/joint_states`, `/tf`, `/clock` | | |
| `/leader/goal` | PoseStamped (latched) | próximo marco: vão → porta → … → objetivo final |
| `/rooms/final_goal` | PoseStamped (latched) | |
| `/rooms/layout` | String JSON (latched) | mapa completo do episódio |
| `/rooms/episode_status` | String JSON, 2 Hz | estado, sala, tempo, colisões, distância |
| `/rooms/episode_result` | String JSON | ao fim de cada episódio |
| `/rooms/reset`, `/rooms/abort` | std_srvs/Trigger | `reset` relê os parâmetros (dá para `ros2 param set /episode_manager num_salas 6` antes) |

## 5. Métricas e logs

Por episódio (`logs/rooms/<run>_<data>/episodes.csv`): `success`, `collision`, `collision_events`, `collision_with` (wall, inner_wall, obstacle_*, robot_pair), `termination` (success, collision, timeout, reset, aborted), `time` [s simulados], `room_reached` (1..N), `rooms_completed`, `gaps_passed`, `final_dist`, comprimento das trajetórias, erro de formação |d_pair − 0,90| médio e máximo, tempo com d_pair < d_safe = 0,65 m e folga mínima.
`summary.json` traz as métricas da Tabela 3 do artigo (taxas de sucesso e de colisão, tempo médio ± desvio dos sucessos, distância final ± desvio) e o histograma da sala alcançada. `trajectories/ep_XXXX.csv` grava a 10 Hz as poses, os comandos, a sala, d_pair, a distância ao objetivo e a folga. `layouts/ep_XXXX.{json,sdf}` guarda o mapa.

## 6. Próximos passos

- [x] Rodar `scripts/sim_rooms.sh` nesta máquina e conferir: spawn, troca de salas a cada reset, LiDAR (21 feixes), `/odom` contra a pose do Gazebo
- [ ] Calibrar o skid-steer: comandar ω = 1 rad/s e medir a guinada real em `/leader/odom`; ajustar `skid_track_factor` (padrão 1,5) e o atrito lateral (`mu2` = 0,6) em `robot_sdf.py`
- [ ] Nó do agente do artigo: montar a observação de 36 dimensões (Eq. 1) a partir de `/leader/odom`, `/follower/odom`, `/leader/scan` e `/leader/goal`, empilhar 3 quadros, escolher 1 de 40 ações a cada 0,2 s (`actions.py`) e publicar em `/leader/cmd_vel`
- [ ] Para treinar no Gazebo: wrapper Gymnasium que chama `/rooms/reset` e lê `/rooms/episode_status`; várias instâncias com `GZ_PARTITION`/`ROS_DOMAIN_ID` diferentes (o artigo usava 12 ambientes paralelos)
- [ ] (Opcional) Sensor de contato do gz para confirmar as colisões geométricas; visual com as malhas do Fuel

## 7. Estado atual

- Pacote `p3at_rooms_sim` criado com gerador, SDF do P3AT, mundo, launch, `episode_manager`, teleop, `send_cmd`, `follower_pd`, `preview_rooms` e `scripts/sim_rooms.sh`.
- **Testado sem simulador:** 19 testes (`test/`), que cobrem determinismo por seed, geometria fixa da Fase 1, limites da Fase 3, encadeamento, passagem livre (60 seeds × 3 fases, além de 20 seeds com 8 obstáculos/sala), JSON, SDF, métricas de sucesso/colisão e as 40 ações.
- **Validado no Gazebo (2026-12-12):** a usuária rodou o `scripts/sim_rooms.sh` na máquina dela e tudo funcionou (simulação, dois P3AT, geração das salas e comandos pelo terminal).
- **Próximo passo:** calibrar o skid-steer (comandar ω = 1 rad/s e medir a guinada em `/leader/odom`) e criar o nó do agente do artigo (§6).

## 8. Log de sessões

| Data | O que foi feito | Próximos passos |
|---|---|---|
| 2026-12-12 | Criação do pacote a partir da Fig. 2 e da Tabela 2 do artigo e das convenções do PIBIC (Jazzy, Harmonic, `/{agente}/odom` em `map`, script com opções `CHAVE=valor`). Fuel conferido (P3AT só em formato antigo) → SDF próprio | Primeira execução; calibrar skid-steer; nó do agente |
| 2026-12-12 | Primeira execução na máquina da usuária: simulação completa funcionando | Calibrar skid-steer; nó do agente do artigo |

## 9. Como rodar

Ver `README.md`. Resumo: `scripts/sim_rooms.sh` (Terminal 1) e `ros2 run p3at_rooms_sim teleop` (Terminal 2). Testes: `cd src/p3at_rooms_sim && PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q test/`.

## 10. Convenções

- Parâmetros do artigo ficam marcados como `[artigo]` em `config/rooms.yaml` e `room_generator.GeneratorConfig`; extensões deste ambiente aparecem como "extensão".
- O gerador não pode depender de ROS (o treino em 2D pode reutilizá-lo).
- Mudanças no gerador mudam os mapas de uma seed. Para comparar modelos, use os layouts salvos ou registre a versão do pacote no run (`run_config.json`).
