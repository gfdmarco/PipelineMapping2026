#!/bin/bash
# fase_a.sh -- A10 v1, Fase A: mapeia normalmente e para sozinho no fim da volta 3
# (pausa o bag, finish_trajectory, write_state -> mapa_fase_a.pbstream), via
# lap3_cutover.py. Mesmos nos de mapeamento do ../replay.sh, lua ORIGINAL
# (fsds_cartographer.lua, intocado).
#
# Uso:
#   ./fase_a.sh [pasta_do_bag]   -> default: ~/Mapping2026/runs/20261107_145701/bag

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPLAY_DIR="$(dirname "$SCRIPT_DIR")"
TESTS_DIR="$(dirname "$REPLAY_DIR")"
M=~/Mapping2026
CONFIG_DIR="$M/SLAM/SLAM/src/first_slam/first_slam/config"
PIPE="$M/Pipeline/src/autonomous_vehicle"
ORIGINAL_RUN_ID=20261107_145701

BAG_DIR="$M/runs/$ORIGINAL_RUN_ID/bag"
[ $# -ge 1 ] && BAG_DIR="$1"
[ -d "$BAG_DIR" ] || { echo "ERRO: bag nao encontrado em $BAG_DIR"; exit 1; }

METADATA="$BAG_DIR/metadata.yaml"
[ -f "$METADATA" ] || { echo "ERRO: $METADATA nao encontrado"; exit 1; }
# so o starting_time de TOPO (rosbag2_bagfile_information.starting_time) -- o
# metadata.yaml tambem tem um starting_time POR ARQUIVO em files[], e um grep
# "starting_time:" simples pega os dois (e concatena os dois valores).
STARTING_TIME_NS=$(python3 -c "
import sys, yaml
with open(sys.argv[1]) as f:
    d = yaml.safe_load(f)
print(d['rosbag2_bagfile_information']['starting_time']['nanoseconds_since_epoch'])
" "$METADATA")
[ -n "$STARTING_TIME_NS" ] || { echo "ERRO: nao consegui ler starting_time de $METADATA"; exit 1; }

# --- ambiente ROS2: igual ao replay.sh ---
ROS_SETUP=/opt/ros/humble/setup.bash
SLAM_SETUP="$M/SLAM/SLAM/install/setup.bash"
if [ -z "$ROS_DISTRO" ]; then
  [ -f "$ROS_SETUP" ] || { echo "ERRO: $ROS_SETUP nao encontrado"; exit 1; }
  source "$ROS_SETUP"
fi
[ -f "$SLAM_SETUP" ] || { echo "ERRO: $SLAM_SETUP nao encontrado (rode colcon build em ~/Mapping2026/SLAM/SLAM)"; exit 1; }
source "$SLAM_SETUP"
echo "=== ROS2 $ROS_DISTRO + workspace SLAM carregados ==="

export MAPPING_RUN_DIR="$M/runs/fase_a_${ORIGINAL_RUN_ID}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAPPING_RUN_DIR"
cp "$CONFIG_DIR/fsds_cartographer.lua" "$MAPPING_RUN_DIR/"
echo "=== RUN_DIR da Fase A: $MAPPING_RUN_DIR ==="
echo "=== Bag de origem: $BAG_DIR (starting_time_ns=$STARTING_TIME_NS) ==="

PATTERNS=(
  "cartographer_node"
  "localizacao/lap3_cutover.py"
  "autonomous_vehicle.odom2d"
  "autonomous_vehicle.cloud_leveler"
  "replay/odom_tf_replay.py"
  "Tests/loop_monitor.py"
  # generico (sem ".*$ORIGINAL_RUN_ID"): o BAG_DIR pode ser outro bag que nao o
  # de origem deste script, e um padrao preso ao ORIGINAL_RUN_ID nao mata o
  # "ros2 bag play" de um bag diferente -- foi assim que um player ficou vivo e
  # pausado depois de uma falha, e na execucao seguinte dois "ros2 bag play"
  # (mesmo node name default rosbag2_player) despausaram juntos.
  "ros2 bag play"
)
kill_pipeline() {
  for p in "${PATTERNS[@]}"; do pkill -INT -f "$p" 2>/dev/null; done
  sleep 2
  for p in "${PATTERNS[@]}"; do pkill -KILL -f "$p" 2>/dev/null; done
}

echo "=== Encerrando sobras de Fases A anteriores ==="
LEFT=0
for p in "${PATTERNS[@]}"; do pgrep -f "$p" >/dev/null && LEFT=1; done
[ $LEFT = 1 ] && { kill_pipeline; echo "(sobras encerradas)"; }

cleanup() {
  trap - EXIT INT TERM
  echo "Encerrando Fase A..."
  kill_pipeline
  if [ -f "$MAPPING_RUN_DIR/FASE_A_ERROR" ]; then
    echo "FASE A FALHOU: $(cat "$MAPPING_RUN_DIR/FASE_A_ERROR")"
  elif [ -f "$MAPPING_RUN_DIR/FASE_A_DONE" ]; then
    echo "Fase A completa. mapa_fase_a.pbstream, pose_fim_volta3.yaml e t3_offset.txt em:"
    echo "  $MAPPING_RUN_DIR"
  fi
}
trap cleanup EXIT INT TERM

echo "=== odom_tf_replay ==="
python3 "$REPLAY_DIR/odom_tf_replay.py" --ros-args -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/odom_tf_replay.log" 2>&1 &

echo "=== odom2d ==="
PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.odom2d import main; main()" \
    --ros-args -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/odom2d.log" 2>&1 &

echo "=== cloud_leveler ==="
PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.cloud_leveler import main; main()" \
    --ros-args -p in_topic:=fsdsLidar3D -p lidar_z:=0.55 -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/cloud_leveler.log" 2>&1 &

echo "=== Cartographer (lua ORIGINAL -- mapeamento normal) ==="
ros2 run cartographer_ros cartographer_node \
    --configuration_directory "$CONFIG_DIR" \
    --configuration_basename fsds_cartographer.lua \
    --ros-args \
    --remap odom:=/mapping/odom_2d \
    --remap points2:=/mapping/points_level \
    --remap imu:=/imu/data \
    -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/cartographer.log" 2>&1 &

echo "=== loop_monitor ==="
python3 "$TESTS_DIR/loop_monitor.py" --ros-args -p use_sim_time:=true \
    > >(tee "$MAPPING_RUN_DIR/loop_monitor.log") 2>&1 &

echo "=== lap3_cutover (detecta o fim da volta 3 e congela o mapa) ==="
python3 "$SCRIPT_DIR/lap3_cutover.py" --ros-args \
    -p use_sim_time:=true \
    -p out_dir:="$MAPPING_RUN_DIR" \
    -p bag_starting_time_ns:="$STARTING_TIME_NS" \
    > >(tee "$MAPPING_RUN_DIR/lap3_cutover.log") 2>&1 &
CUTOVER_PID=$!

sleep 2   # da tempo dos nos subirem antes do bag comecar a publicar

echo "=== ros2 bag play ($BAG_DIR) -- bag inteiro, lap3_cutover para sozinho ==="
ros2 bag play "$BAG_DIR" --clock --rate 1.0 \
    --qos-profile-overrides-path "$REPLAY_DIR/qos_overrides.yaml" \
    --topics /fsdsLidar3D /imu/odometry /imu/data /imu/velocity /imu/nav_sat_fix \
             /sbg_mock/odom_in_world /gt/odom /gt/cones /lidar_node/cones /fsdsCones /tf_static &
BAG_PID=$!

echo "=== esperando o lap3_cutover fechar a volta 3 (sem timeout global -- ele mesmo tem timeout de 20s por passo) ==="
until [ -f "$MAPPING_RUN_DIR/FASE_A_DONE" ] || [ -f "$MAPPING_RUN_DIR/FASE_A_ERROR" ] \
      || ! kill -0 "$CUTOVER_PID" 2>/dev/null || ! kill -0 "$BAG_PID" 2>/dev/null; do
  sleep 0.5
done

if [ -f "$MAPPING_RUN_DIR/FASE_A_ERROR" ]; then
  echo "FASE A FALHOU: $(cat "$MAPPING_RUN_DIR/FASE_A_ERROR")"
  exit 1
fi
if ! [ -f "$MAPPING_RUN_DIR/FASE_A_DONE" ]; then
  if ! kill -0 "$CUTOVER_PID" 2>/dev/null; then
    echo "ERRO: lap3_cutover.py morreu sem deixar sentinela -- confira $MAPPING_RUN_DIR/lap3_cutover.log"
  else
    echo "ERRO: o bag terminou (voltas 1-17 inteiras) antes do lap3_cutover fechar a volta 3 -- confira $MAPPING_RUN_DIR/lap3_cutover.log"
  fi
  exit 1
fi
