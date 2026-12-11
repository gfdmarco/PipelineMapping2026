#!/bin/bash
# rodar_replay.sh -- reproduz um run gravado por rodar_simulacao.sh, sem FSDS, usando o bag.
#
# O bag NAO tem /tf (de proposito, ver rodar_simulacao.sh): a TF odom->base_link que no run
# ao vivo vinha do sbg_mock.py (API do FSDS, nao de um topico ROS) e reconstruida
# aqui pelo odom_tf_replay.py a partir de /imu/odometry. /mapping/points_level e
# /mapping/odom_2d gravados NAO sao tocados do bag: cloud_leveler e odom2d rodam
# de novo em cima dos topicos crus (fsdsLidar3D, /imu/odometry), igual ao run ao
# vivo. O Cartographer e o cartographer_occupancy_grid_node (para o /map; o run
# ao vivo nao sobe esse ultimo) sao os mesmos do pipeline ao vivo.
#
# Uso:
#   ./rodar_replay.sh [pasta_do_bag]      -> default: <raiz>/runs/20261107_145701/bag
#   ./rodar_replay.sh --rate 2.0 [pasta]  -> toca o bag 2x mais rapido
#   ./rodar_replay.sh --no-viz [pasta]    -> sem viz_node.py (so o essencial p/ o mapa)
#
# Abra o RViz (replay/fsds_replay.rviz, com use_sim_time:=true) ANTES de rodar este
# script -- ver replay/README.md.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MAPPING_ROOT="$(dirname "$SCRIPT_DIR")"
export MAPPING_ENGINE_DIR="${MAPPING_ENGINE_DIR:-$(dirname "$MAPPING_ROOT")/mapping_engine}"
M="$MAPPING_ROOT"
CONFIG_DIR="$M/src/slam/config"
PIPE="$M/src/pipeline/autonomous_vehicle"
ORIGINAL_RUN_ID=20261107_145701

RATE=1.0
RUN_VIZ=1
BAG_DIR="$M/runs/$ORIGINAL_RUN_ID/bag"
while [ $# -gt 0 ]; do
  case "$1" in
    --rate) RATE="$2"; shift 2;;
    --no-viz) RUN_VIZ=0; shift;;
    *) BAG_DIR="$1"; shift;;
  esac
done
[ -d "$BAG_DIR" ] || { echo "ERRO: bag nao encontrado em $BAG_DIR"; exit 1; }

# --- ambiente ROS2: igual ao rodar_simulacao.sh ---
ROS_SETUP=/opt/ros/humble/setup.bash
if [ -z "$ROS_DISTRO" ]; then
  [ -f "$ROS_SETUP" ] || { echo "ERRO: $ROS_SETUP nao encontrado"; exit 1; }
  source "$ROS_SETUP"
fi
echo "=== ROS2 $ROS_DISTRO carregado ==="

export MAPPING_RUN_DIR="$M/runs/replay_${ORIGINAL_RUN_ID}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAPPING_RUN_DIR"
cp "$CONFIG_DIR/fsds_cartographer.lua" "$MAPPING_RUN_DIR/"
echo "=== RUN_DIR do replay: $MAPPING_RUN_DIR ==="
echo "=== Bag de origem: $BAG_DIR ==="

# Mesma logica do rodar_simulacao.sh: `ros2 run` e processo filho, matar so ele deixa o
# cartographer_node vivo publicando map->odom por cima do proximo replay.
PATTERNS=(
  "cartographer_occupancy_grid_node"
  "cartographer_node"
  "replay/odom_tf_replay.py"
  "autonomous_vehicle.odom2d"
  "autonomous_vehicle.cloud_leveler"
  "monitores/loop_monitor.py"
  "monitores/viz_node.py"
  "ros2 bag play.*$ORIGINAL_RUN_ID"
)
kill_pipeline() {
  for p in "${PATTERNS[@]}"; do pkill -INT -f "$p" 2>/dev/null; done
  sleep 2
  for p in "${PATTERNS[@]}"; do pkill -KILL -f "$p" 2>/dev/null; done
}

echo "=== Encerrando sobras de replays anteriores ==="
LEFT=0
for p in "${PATTERNS[@]}"; do pgrep -f "$p" >/dev/null && LEFT=1; done
if [ $LEFT = 1 ]; then
  kill_pipeline
  echo "(sobras encerradas)"
fi

cleanup() {
  trap - EXIT INT TERM
  echo "Encerrando replay..."
  kill_pipeline
  echo "Logs e loopMonitor.jsonl em $MAPPING_RUN_DIR"
  echo "Comparacao: ver $SCRIPT_DIR/replay/README.md (passo de comparar loopMonitor.jsonl com o run original $ORIGINAL_RUN_ID)"
}
trap cleanup EXIT INT TERM

echo "=== odom_tf_replay: TF odom->base_link reconstruida de /imu/odometry ==="
python3 "$SCRIPT_DIR/replay/odom_tf_replay.py" --ros-args -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/odom_tf_replay.log" 2>&1 &

echo "=== odom2d: odometria 2D (so yaw, z=0) da INS para o Cartographer ==="
# mesmos YAML do run ao vivo (config/ do pacote, no codigo-fonte)
PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.odom2d import main; main()" \
    --ros-args --params-file "$PIPE/config/odom2d.yaml" -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/odom2d.log" 2>&1 &

echo "=== cloud_leveler: nuvem crua -> nivelada pelo chao, para o Cartographer ==="
PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.cloud_leveler import main; main()" \
    --ros-args --params-file "$PIPE/config/cloud_leveler.yaml" -p in_topic:=fsdsLidar3D -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/cloud_leveler.log" 2>&1 &

echo "=== Cartographer ==="
ros2 run cartographer_ros cartographer_node \
    --configuration_directory "$CONFIG_DIR" \
    --configuration_basename fsds_cartographer.lua \
    --ros-args \
    --remap odom:=/mapping/odom_2d \
    --remap points2:=/mapping/points_level \
    --remap imu:=/imu/data \
    -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/cartographer.log" 2>&1 &

echo "=== cartographer_occupancy_grid_node (/map -- o run ao vivo nao sobe este node) ==="
ros2 run cartographer_ros cartographer_occupancy_grid_node \
    --resolution 0.05 \
    --ros-args -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/occupancy_grid.log" 2>&1 &

echo "=== loop_monitor (loop closures, saltos map->odom, erro vs GT) ==="
python3 "$SCRIPT_DIR/monitores/loop_monitor.py" --ros-args -p use_sim_time:=true \
    > >(tee "$MAPPING_RUN_DIR/loop_monitor.log") 2>&1 &

if [ $RUN_VIZ = 1 ]; then
  echo "=== viz_node (RViz) ==="
  python3 "$SCRIPT_DIR/monitores/viz_node.py" --ros-args -p use_sim_time:=true \
      > "$MAPPING_RUN_DIR/viz.log" 2>&1 &
fi

sleep 2   # da tempo dos nos subirem antes do bag comecar a publicar

echo "=== ros2 bag play ($BAG_DIR, rate=$RATE) ==="
echo "(toca so os topicos crus: cloud_leveler e odom2d geram de novo /mapping/points_level e /mapping/odom_2d)"
ros2 bag play "$BAG_DIR" --clock --rate "$RATE" \
    --qos-profile-overrides-path "$SCRIPT_DIR/replay/qos_overrides.yaml" \
    --topics /fsdsLidar3D /imu/odometry /imu/data /imu/velocity /imu/nav_sat_fix \
             /sbg_mock/odom_in_world /gt/odom /gt/cones /lidar_node/cones /fsdsCones /tf_static

echo "=== bag terminou; encerrando o resto do pipeline ==="
