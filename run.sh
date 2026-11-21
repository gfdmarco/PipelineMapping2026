#!/bin/bash
# run.sh -- sobe o pipeline completo de SLAM no FSDS com telemetria.
#
# Pre-requisito: FSDS aberto (mapa carregado). O source do ROS2 (humble) e do
# workspace do SLAM e feito aqui mesmo.
#
# Uso:
#   ./run.sh              -> bridge + Cartographer + loop_monitor + viz + CarNode + map_viewer + rosbag
#   ./run.sh --no-car     -> sem CarNode (dirige voce, ou so para olhar o SLAM)
#   ./run.sh --no-viewer  -> sem matplotlib (rodadas longas)
#   ./run.sh --no-bag     -> sem gravar rosbag (a gravacao ocupa ~0,5 MB/s)
#   INS_ERROR=gt ./run.sh    -> INS perfeita (depuracao)
#   INS_ERROR=drift ./run.sh -> odometria com deriva antiga (comparar com runs ate 22/10)
#   (default INS_ERROR=ins: erros do SBG Ellipse2-D; ODOM_MODE ainda e aceito)
#
# INS: o sbg_mock.py faz o papel do driver do SBG Ellipse2-D (mesmos topicos
# /imu/*, mesma TF odom->base_link, mesmo YAML do driver: sbg_mock.yaml). No
# carro, troque o sbg_mock pelo sbg_device e nada mais muda.
#
# Tudo grava em ~/Mapping2026/runs/<data_hora>/ (*.jsonl, *.log e o rosbag em
# bag/, com os mesmos topicos do bag_volta_gt para o replay offline). No fim:
#   python3 analysis/analyze_runs.py ~/Mapping2026/runs/<data_hora>

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
M=~/Mapping2026
CONFIG_DIR="$M/SLAM/SLAM/src/first_slam/first_slam/config"
BRIDGE="$M/SLAM/SLAM/src/simulator_comunication/simulator_comunication/main.py"
SBG_MOCK="$M/SLAM/SLAM/src/simulator_comunication/simulator_comunication/sbg_mock.py"
SBG_YAML="$M/SLAM/SLAM/src/simulator_comunication/simulator_comunication/sbg_mock.yaml"
INS_ERROR=${INS_ERROR:-${ODOM_MODE:-ins}}
PIPE="$M/Pipeline/src/autonomous_vehicle"

RUN_CAR=1; RUN_VIEWER=1; RUN_BAG=1
for a in "$@"; do
  case $a in --no-car) RUN_CAR=0;; --no-viewer) RUN_VIEWER=0;; --no-bag) RUN_BAG=0;; esac
done

# --- ambiente ROS2: dispensa o source manual em cada terminal ---
ROS_SETUP=/opt/ros/humble/setup.bash
SLAM_SETUP="$M/SLAM/SLAM/install/setup.bash"
if [ -z "$ROS_DISTRO" ]; then
  [ -f "$ROS_SETUP" ] || { echo "ERRO: $ROS_SETUP nao encontrado"; exit 1; }
  source "$ROS_SETUP"
fi
[ -f "$SLAM_SETUP" ] || { echo "ERRO: $SLAM_SETUP nao encontrado (rode colcon build em ~/Mapping2026/SLAM/SLAM)"; exit 1; }
source "$SLAM_SETUP"
echo "=== ROS2 $ROS_DISTRO + workspace SLAM carregados ==="

export MAPPING_RUN_DIR="$M/runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAPPING_RUN_DIR"
echo "$MAPPING_RUN_DIR" > "$M/runs/CURRENT"      # outros terminais caem na mesma pasta
cp "$CONFIG_DIR/fsds_cartographer.lua" "$MAPPING_RUN_DIR/"   # config usada fica junto do run
cp "$SBG_YAML" "$MAPPING_RUN_DIR/"                            # idem para a INS
echo "=== RUN_DIR: $MAPPING_RUN_DIR ==="

# Processos do pipeline. `ros2 run` abre o no como processo FILHO: matar so o
# `ros2 run` deixava o cartographer_node vivo, e cada run antigo continuava
# publicando a TF map->odom junto com o novo (a "teia de aranha" no viewer).
PATTERNS=(
  "cartographer_node"
  "static_transform_publisher.*lidar_link"
  "static_transform_publisher.*imu_link"
  "simulator_comunication/main.py"
  "simulator_comunication/sbg_mock.py"
  "autonomous_vehicle.odom2d"
  "autonomous_vehicle.cloud_leveler"
  "Tests/loop_monitor.py"
  "Tests/viz_node.py"
  "Tests/map_viewer.py"
  "autonomous_vehicle.carNode"
)
kill_pipeline() {
  for p in "${PATTERNS[@]}"; do pkill -INT -f "$p" 2>/dev/null; done
  sleep 2
  for p in "${PATTERNS[@]}"; do pkill -KILL -f "$p" 2>/dev/null; done
}

echo "=== Encerrando sobras de runs anteriores ==="
LEFT=0
for p in "${PATTERNS[@]}"; do pgrep -f "$p" >/dev/null && LEFT=1; done
if [ $LEFT = 1 ]; then
  pgrep -af "$(IFS='|'; echo "${PATTERNS[*]}")" | grep -v pgrep
  kill_pipeline
  echo "(sobras encerradas)"
fi

# Topicos gravados: os mesmos do bag_volta_gt (bag_to_offline.py / carto_offline
# usam esse conjunto). /tf fica de fora de proposito: no replay o Cartographer
# publica o map->odom de novo e o /tf gravado brigaria com ele.
# (fsdsOdometry/fsdsImu deixaram de existir em 23/10: a INS agora e /imu/*)
BAG_TOPICS=(fsdsLidar3D /mapping/points_level /mapping/odom_2d /imu/odometry /imu/data /imu/velocity /imu/nav_sat_fix
            /sbg_mock/odom_in_world /gt/odom /gt/cones /lidar_node/cones fsdsCones /tf_static)
BAG_PID=""
stop_bag() {
  # o rosbag precisa de SIGINT e de alguns segundos para fechar o arquivo e
  # escrever o metadata.yaml; matar com -KILL deixa o bag ilegivel
  [ -n "$BAG_PID" ] || return
  if kill -0 "$BAG_PID" 2>/dev/null; then
    echo "Fechando o rosbag..."
    kill -CONT "$BAG_PID" 2>/dev/null   # se tiver sido parado, o INT so chega apos o CONT
    kill -INT "$BAG_PID" 2>/dev/null
    for _ in $(seq 1 20); do kill -0 "$BAG_PID" 2>/dev/null || break; sleep 0.5; done
    kill -0 "$BAG_PID" 2>/dev/null && { echo "(rosbag nao fechou em 10 s, forcando)"; kill -KILL "$BAG_PID"; }
  fi
  BAG_PID=""
}

cleanup() {
  trap - EXIT INT TERM
  echo "Encerrando..."
  stop_bag
  kill_pipeline
  echo "Logs em $MAPPING_RUN_DIR"
  [ $RUN_BAG = 1 ] && echo "Rosbag em $MAPPING_RUN_DIR/bag"
  echo "Analise: python3 $SCRIPT_DIR/analysis/analyze_runs.py $MAPPING_RUN_DIR"
}
trap cleanup EXIT INT TERM

echo "=== TF base_link -> lidar_link (Lidar1 do settings.json: x=0.45 z=0.55) ==="
ros2 run tf2_ros static_transform_publisher \
    --x 0.45 --y 0 --z 0.55 --roll 0 --pitch 0 --yaw 0 \
    --frame-id base_link --child-frame-id lidar_link &

echo "=== TF base_link -> imu_link (identidade: a TF odom->base_link da INS ja e no ponto da IMU) ==="
ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
    --frame-id base_link --child-frame-id imu_link &

echo "=== Bridge FSDS (LiDAR, cones, ground truth) ==="
python3 "$BRIDGE" > >(tee "$MAPPING_RUN_DIR/bridge.log") 2>&1 &
sleep 4   # YOLO carregando (e o reset do carro na largada, antes do 1o fix da INS)

echo "=== INS: sbg_mock (SBG Ellipse2-D, erro=$INS_ERROR) ==="
python3 "$SBG_MOCK" --ros-args --params-file "$SBG_YAML" -p mock.error_model:=$INS_ERROR \
    > >(tee "$MAPPING_RUN_DIR/sbg_mock.log") 2>&1 &

# O Cartographer so sobe com a INS ALINHADA (NAV_POSITION = 1a /imu/odometry):
# antes disso nao ha odometria e ele comecava a trajetoria so com LiDAR (run
# 20261023_105905: 44 nuvens antes da 1a odometria). No carro vale o mesmo.
echo "=== Esperando a INS alinhar (/imu/odometry) ==="
if timeout 60 ros2 topic echo --once /imu/odometry nav_msgs/msg/Odometry > /dev/null 2>&1; then
  echo "(INS alinhada)"
else
  echo "AVISO: /imu/odometry nao apareceu em 60 s (ver $MAPPING_RUN_DIR/sbg_mock.log); subindo o Cartographer mesmo assim"
fi

echo "=== odom2d: odometria 2D (so yaw, z=0) da INS para o Cartographer ==="
# a variacao de roll/pitch da INS fazia o Cartographer 2D inclinar a nuvem e
# girar o mapa (run 20261023_111513: 17.6 m de erro -> 0.48 m no replay)
PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.odom2d import main; main()" \
    > "$MAPPING_RUN_DIR/odom2d.log" 2>&1 &

echo "=== cloud_leveler: nuvem crua -> nivelada pelo chao, para o Cartographer ==="
# o bridge publica a nuvem CRUA em fsdsLidar3D (como um LiDAR real); no carro,
# o mesmo no le o topico do LiDAR (in_topic) com lidar_z medido na montagem
PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.cloud_leveler import main; main()" \
    --ros-args -p in_topic:=fsdsLidar3D -p lidar_z:=0.55 \
    > "$MAPPING_RUN_DIR/cloud_leveler.log" 2>&1 &

echo "=== Cartographer ==="
ros2 run cartographer_ros cartographer_node \
    --configuration_directory "$CONFIG_DIR" \
    --configuration_basename fsds_cartographer.lua \
    --ros-args \
    --remap odom:=/mapping/odom_2d \
    --remap points2:=/mapping/points_level \
    --remap imu:=/imu/data \
    > "$MAPPING_RUN_DIR/cartographer.log" 2>&1 &

if [ $RUN_BAG = 1 ]; then
  echo "=== rosbag -> $MAPPING_RUN_DIR/bag ==="
  # set -m: grupo de processos proprio. Sem isso, num script o processo em
  # segundo plano nasce IGNORANDO o SIGINT e o stop_bag nao conseguiria
  # fecha-lo direito. Assim o Ctrl+C do terminal tambem nao o atinge: quem
  # fecha o bag (com calma) e o cleanup.
  set -m
  # < /dev/null: o rosbag do Humble le o teclado (espaco = pausar); em grupo
  # proprio, ler o terminal faz o processo ser PARADO (SIGTTIN) e nada grava
  ros2 bag record -o "$MAPPING_RUN_DIR/bag" "${BAG_TOPICS[@]}" \
      < /dev/null > "$MAPPING_RUN_DIR/bag.log" 2>&1 &
  BAG_PID=$!
  set +m
fi

echo "=== loop_monitor (loop closures, saltos map->odom, erro vs GT) ==="
python3 "$SCRIPT_DIR/loop_monitor.py" > >(tee "$MAPPING_RUN_DIR/loop_monitor.log") 2>&1 &

echo "=== viz_node (RViz) ==="
python3 "$SCRIPT_DIR/viz_node.py" > "$MAPPING_RUN_DIR/viz.log" 2>&1 &

if [ $RUN_CAR = 1 ]; then
  echo "=== CarNode ==="
  PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.carNode import main; main()" \
      > >(tee "$MAPPING_RUN_DIR/carnode.log") 2>&1 &
  fi

if [ $RUN_VIEWER = 1 ]; then
  echo "=== map_viewer (feche a janela para encerrar) ==="
  python3 "$SCRIPT_DIR/map_viewer.py"
else
  echo "=== rodando sem viewer: Ctrl+C para encerrar ==="
  wait
fi
