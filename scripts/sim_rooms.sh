#!/usr/bin/env bash
# Sobe a simulação das salas encadeadas: Gazebo Harmonic + 2 P3AT (leader/follower) +
# ponte ROS 2 + episode_manager. Compila o pacote antes (BUILD=0 pula).
#
# Opções (variáveis de ambiente ou argumentos CHAVE=valor; argumentos nome:=valor vão
# direto para o launch):
#   HEADLESS=1          sem a interface gráfica do Gazebo
#   NUM_SALAS=3         salas por episódio
#   SEED=-1             -1 aleatória; >=0 reproduzível
#   EVAL=1              modo avaliação: episódio i usa SEED+i (SEED padrão 42)
#   EVAL_EPISODES=0     episódios da avaliação (0 = sem limite)
#   PHASE=3             fase do currículo (1, 2, 3); PHASE_PROGRESS=0..1 para a fase 2
#   FOLLOWER=teleop     teleop (terminal) | pd (seguidor PD do artigo)
#   TELEOP=1            abre o teleop do líder num terminal novo (gnome-terminal/xterm)
#   BUILD=1             colcon build --symlink-install antes de subir
#
# Ex.: scripts/sim_rooms.sh NUM_SALAS=5 SEED=42 EVAL=1 EVAL_EPISODES=50 HEADLESS=1
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
LAUNCH_EXTRA=()
KNOWN="HEADLESS NUM_SALAS SEED EVAL EVAL_EPISODES PHASE PHASE_PROGRESS FOLLOWER TELEOP BUILD"

for arg in "$@"; do
  case "$arg" in
    *:=*) LAUNCH_EXTRA+=("$arg") ;;
    *=*)
      key="${arg%%=*}"
      if [[ " $KNOWN " == *" $key "* ]]; then export "$arg"
      else echo "opção desconhecida: $key (válidas: $KNOWN, ou nome:=valor do launch)"; exit 2; fi ;;
    -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
    *) echo "argumento não reconhecido: $arg (use CHAVE=valor)"; exit 2 ;;
  esac
done

HEADLESS="${HEADLESS:-0}"; BUILD="${BUILD:-1}"; TELEOP="${TELEOP:-0}"
FOLLOWER="${FOLLOWER:-teleop}"

set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

missing=()
for pkg in ros_gz_sim ros_gz_bridge; do
  ros2 pkg prefix "$pkg" >/dev/null 2>&1 || missing+=("$pkg")
done
if ((${#missing[@]})); then
  echo "faltam pacotes: ${missing[*]}"
  echo "instale com: sudo apt install ros-${ROS_DISTRO}-ros-gz"
  exit 1
fi
command -v gz >/dev/null || { echo "comando 'gz' não encontrado (Gazebo Harmonic)"; exit 1; }

cd "$WS_DIR"
if [[ "$BUILD" == "1" ]]; then
  colcon build --symlink-install --packages-select p3at_rooms_sim
fi
set +u
source "$WS_DIR/install/setup.bash"
set -u

ARGS=("follower:=${FOLLOWER}")
[[ "$HEADLESS" == "1" ]] && ARGS+=("gui:=false")
[[ -n "${NUM_SALAS:-}" ]] && ARGS+=("num_salas:=${NUM_SALAS}")
[[ -n "${PHASE:-}" ]] && ARGS+=("phase:=${PHASE}")
[[ -n "${PHASE_PROGRESS:-}" ]] && ARGS+=("phase_progress:=${PHASE_PROGRESS}")
[[ -n "${EVAL_EPISODES:-}" ]] && ARGS+=("eval_episodes:=${EVAL_EPISODES}")
if [[ "${EVAL:-0}" == "1" ]]; then
  ARGS+=("eval_mode:=true" "seed:=${SEED:-42}")
elif [[ -n "${SEED:-}" ]]; then
  ARGS+=("seed:=${SEED}")
fi

mkdir -p "$WS_DIR/logs/sim"
LOG="$WS_DIR/logs/sim/rooms_$(date +%Y%m%d_%H%M%S).log"
echo "log do launch: $LOG"

if [[ "$TELEOP" == "1" ]]; then
  TCMD="source /opt/ros/${ROS_DISTRO}/setup.bash; source '$WS_DIR/install/setup.bash'; sleep 8; ros2 run p3at_rooms_sim teleop; exec bash"
  if command -v gnome-terminal >/dev/null; then gnome-terminal -- bash -c "$TCMD" &
  elif command -v xterm >/dev/null; then xterm -e bash -c "$TCMD" &
  else echo "sem gnome-terminal/xterm: rode 'ros2 run p3at_rooms_sim teleop' em outro terminal"; fi
fi

# Ctrl-C vai para o launch, que derruba gz sim, bridge e nós
exec ros2 launch p3at_rooms_sim rooms_sim.launch.py "${ARGS[@]}" \
  ${LAUNCH_EXTRA[@]+"${LAUNCH_EXTRA[@]}"} > >(tee "$LOG") 2>&1
