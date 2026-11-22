#!/bin/bash
# fase_b.sh -- A10 v1, Fase B: carrega o mapa_fase_a.pbstream em localizacao
# pura (pure_localization_trimmer), toca o bag pausado exatamente em T3, chama
# /start_trajectory com a pose exata do fim da volta 3, e so depois despausa.
#
# Uso:
#   ./fase_b.sh <pasta_da_fase_a> [pasta_do_bag]
#   (pasta_da_fase_a = o runs/fase_a_20261107_145701_<ts> que o fase_a.sh gerou)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPLAY_DIR="$(dirname "$SCRIPT_DIR")"
TESTS_DIR="$(dirname "$REPLAY_DIR")"
M=~/Mapping2026
PIPE="$M/Pipeline/src/autonomous_vehicle"
ORIGINAL_RUN_ID=20261107_145701

[ $# -ge 1 ] || { echo "Uso: $0 <pasta_da_fase_a> [pasta_do_bag]"; exit 1; }
FASE_A_DIR="$1"
BAG_DIR="$M/runs/$ORIGINAL_RUN_ID/bag"
[ $# -ge 2 ] && BAG_DIR="$2"

POSE_YAML="$FASE_A_DIR/pose_fim_volta3.yaml"
T3_FILE="$FASE_A_DIR/t3_offset.txt"
PBSTREAM="$FASE_A_DIR/mapa_fase_a.pbstream"
for f in "$POSE_YAML" "$T3_FILE" "$PBSTREAM"; do
  [ -f "$f" ] || { echo "ERRO: $f nao encontrado (rode fase_a.sh primeiro)"; exit 1; }
done
[ -d "$BAG_DIR" ] || { echo "ERRO: bag nao encontrado em $BAG_DIR"; exit 1; }
T3=$(cat "$T3_FILE")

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

# --- ambiente ROS2: igual ao replay.sh/fase_a.sh ---
ROS_SETUP=/opt/ros/humble/setup.bash
SLAM_SETUP="$M/SLAM/SLAM/install/setup.bash"
if [ -z "$ROS_DISTRO" ]; then
  [ -f "$ROS_SETUP" ] || { echo "ERRO: $ROS_SETUP nao encontrado"; exit 1; }
  source "$ROS_SETUP"
fi
[ -f "$SLAM_SETUP" ] || { echo "ERRO: $SLAM_SETUP nao encontrado (rode colcon build em ~/Mapping2026/SLAM/SLAM)"; exit 1; }
source "$SLAM_SETUP"
echo "=== ROS2 $ROS_DISTRO + workspace SLAM carregados ==="

export MAPPING_RUN_DIR="$M/runs/fase_b_${ORIGINAL_RUN_ID}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAPPING_RUN_DIR"
cp "$SCRIPT_DIR/fsds_cartographer_localization.lua" "$MAPPING_RUN_DIR/"
echo "=== RUN_DIR da Fase B: $MAPPING_RUN_DIR ==="
echo "=== Fase A: $FASE_A_DIR (T3=$T3 s) -- bag: $BAG_DIR ==="

PATTERNS=(
  "cartographer_occupancy_grid_node"
  "cartographer_node"
  "localizacao/fase_b_start.py"
  "localizacao/static_tf_replay.py"
  "localizacao/dedup_relay.py"
  "autonomous_vehicle.odom2d"
  "autonomous_vehicle.cloud_leveler"
  "replay/odom_tf_replay.py"
  "Tests/loop_monitor.py"
  "ros2 bag record.*tracked_pose"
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

echo "=== Encerrando sobras de Fases B anteriores ==="
LEFT=0
for p in "${PATTERNS[@]}"; do pgrep -f "$p" >/dev/null && LEFT=1; done
[ $LEFT = 1 ] && { kill_pipeline; echo "(sobras encerradas)"; }

cleanup() {
  trap - EXIT INT TERM
  echo "Encerrando Fase B..."
  kill_pipeline
  echo "=== Resumo dos dedup_relay (repassadas/descartadas) ==="
  for f in "$MAPPING_RUN_DIR"/dedup_*.log; do
    [ -f "$f" ] || continue
    echo "-- $(basename "$f"):"
    grep "total:" "$f" | tail -n1
  done
  echo "Logs, loopMonitor.jsonl e tracked_pose em $MAPPING_RUN_DIR"
}
trap cleanup EXIT INT TERM

echo "=== Cartographer (lua de LOCALIZACAO, carregando $PBSTREAM congelado) ==="
# odom/points2/imu remapeados para os dedup_relay.py (abaixo), nao direto para
# /mapping/odom_2d, /mapping/points_level, /imu/data: no resume do
# --start-offset o ros2 bag play pode publicar duas vezes a mensagem mais
# proxima do ponto de corte (confirmado no bag 20261122_100543), e o
# Cartographer aborta com carimbo repetido ("data.time > ...->first").
ros2 run cartographer_ros cartographer_node \
    --configuration_directory "$SCRIPT_DIR" \
    --configuration_basename fsds_cartographer_localization.lua \
    --load_state_filename "$PBSTREAM" \
    --load_frozen_state=true \
    --start_trajectory_with_default_topics=false \
    --ros-args \
    --remap odom:=/localizacao/odom_2d \
    --remap points2:=/localizacao/points_level \
    --remap imu:=/localizacao/imu \
    -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/cartographer.log" 2>&1 &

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

echo "=== cartographer_occupancy_grid_node (/map) ==="
ros2 run cartographer_ros cartographer_occupancy_grid_node \
    --resolution 0.05 \
    --ros-args -p use_sim_time:=true \
    > "$MAPPING_RUN_DIR/occupancy_grid.log" 2>&1 &

echo "=== loop_monitor ==="
python3 "$TESTS_DIR/loop_monitor.py" --ros-args -p use_sim_time:=true \
    > >(tee "$MAPPING_RUN_DIR/loop_monitor.log") 2>&1 &

echo "=== gravando /tracked_pose ==="
ros2 bag record -o "$MAPPING_RUN_DIR/tracked_pose" /tracked_pose \
    < /dev/null > "$MAPPING_RUN_DIR/tracked_pose_record.log" 2>&1 &

echo "=== static_tf_replay (base_link->lidar_link/imu_link -- /tf_static do bag INTEIRO, "
echo "    porque --start-offset pula o /tf_static gravado so uma vez no comeco) ==="
python3 "$SCRIPT_DIR/static_tf_replay.py" --ros-args \
    -p use_sim_time:=true \
    -p bag_dir:="$BAG_DIR" \
    > "$MAPPING_RUN_DIR/static_tf_replay.log" 2>&1 &

echo "=== dedup_relay x3 (descartam mensagem duplicada no resume do --start-offset) ==="
python3 "$SCRIPT_DIR/dedup_relay.py" --ros-args -p use_sim_time:=true \
    -p in_topic:=/mapping/odom_2d -p out_topic:=/localizacao/odom_2d \
    -p msg_type:=Odometry -p depth:=50 \
    > "$MAPPING_RUN_DIR/dedup_odom.log" 2>&1 &
python3 "$SCRIPT_DIR/dedup_relay.py" --ros-args -p use_sim_time:=true \
    -p in_topic:=/imu/data -p out_topic:=/localizacao/imu \
    -p msg_type:=Imu -p depth:=50 \
    > "$MAPPING_RUN_DIR/dedup_imu.log" 2>&1 &
python3 "$SCRIPT_DIR/dedup_relay.py" --ros-args -p use_sim_time:=true \
    -p in_topic:=/mapping/points_level -p out_topic:=/localizacao/points_level \
    -p msg_type:=PointCloud2 -p depth:=10 \
    > "$MAPPING_RUN_DIR/dedup_points_level.log" 2>&1 &

sleep 3   # da tempo do cartographer_node carregar o pbstream antes do bag/fase_b_start

echo "=== ros2 bag play ($BAG_DIR, --start-offset $T3, pausado) ==="
# /tf_static NAO entra nos --topics: com --start-offset ele nunca chegaria de
# qualquer forma (so existe gravado no comeco do bag) -- quem publica essas TFs
# na Fase B e o static_tf_replay.py acima, direto do bag inteiro.
set -m
ros2 bag play "$BAG_DIR" --clock --rate 1.0 \
    --start-offset "$T3" --start-paused \
    --qos-profile-overrides-path "$REPLAY_DIR/qos_overrides.yaml" \
    --topics /fsdsLidar3D /imu/odometry /imu/data /imu/velocity /imu/nav_sat_fix \
             /sbg_mock/odom_in_world /gt/odom /gt/cones /lidar_node/cones /fsdsCones \
    < /dev/null > "$MAPPING_RUN_DIR/bag_play.log" 2>&1 &
BAG_PID=$!
set +m

echo "=== fase_b_start: confere TF estatica, espera o clock sim em T3, consulta pose-ancora, start_trajectory, resume ==="
python3 "$SCRIPT_DIR/fase_b_start.py" --ros-args \
    -p use_sim_time:=true \
    -p pose_yaml:="$POSE_YAML" \
    -p bag_starting_time_ns:="$STARTING_TIME_NS" \
    -p t3:="$T3" \
    -p configuration_directory:="$SCRIPT_DIR" \
    -p configuration_basename:=fsds_cartographer_localization.lua \
    2>&1 | tee "$MAPPING_RUN_DIR/fase_b_start.log"
RC=${PIPESTATUS[0]}
if [ $RC -ne 0 ]; then
  echo "ERRO: fase_b_start.py falhou (rc=$RC) -- confira $MAPPING_RUN_DIR/fase_b_start.log, "
  echo "  $MAPPING_RUN_DIR/static_tf_replay.log e $MAPPING_RUN_DIR/cartographer.log"
  exit 1
fi

echo "=== Fase B tocando (despausada) -- aguardando o bag terminar ==="
wait "$BAG_PID"
echo "=== bag da Fase B terminou ==="
