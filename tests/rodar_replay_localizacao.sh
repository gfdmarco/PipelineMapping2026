#!/bin/bash
# rodar_replay_localizacao.sh -- A10 v2: mapeia e troca para localizacao pura NUMA EXECUCAO SO,
# com o bag tocando do inicio ao fim, sem pausa e sem --start-offset. Quem
# decide e executa a troca e o troca_v2.py (sem GT); ver src/slam/README.md.
#
# Uso:
#   ./rodar_replay_localizacao.sh --modo a|b [--lua arquivo.lua] [pasta_do_bag]
#     a: finish + write_state + reinicia o cartographer_node com
#        -load_state_filename -load_frozen_state (trajetoria 0 FROZEN, como a v1)
#     b: finish + start_trajectory no mesmo no (trajetoria 0 FINISHED)
#   --lua: lua de MAPEAMENTO no lugar do original (caminho absoluto ou relativo
#        a src/slam/config), ex. fsds_cartographer_janela25.lua. So no modo b: la o
#        POSE_GRAPH inteiro vem desse lua (no modo a o no recarregado usa o da v1).
#        O nome da pasta do run ganha o sufixo _<nome do lua sem .lua>.
#   default do bag: <raiz>/runs/20261107_145701/bag
#
# Sem --lua, usa o lua ORIGINAL (src/slam/config/fsds_cartographer.lua) para mapear
# e o lua de localizacao da v1 (src/slam/config/) para localizar.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MAPPING_ROOT="$(dirname "$SCRIPT_DIR")"
export MAPPING_ENGINE_DIR="${MAPPING_ENGINE_DIR:-$(dirname "$MAPPING_ROOT")/mapping_engine}"
M="$MAPPING_ROOT"
REPLAY_DIR="$SCRIPT_DIR/replay"           # odom_tf_replay.py, static_tf_replay.py, qos_overrides.yaml
CONFIG_DIR="$M/src/slam/config"          # os 3 lua
SLAM_PKG="$M/src/slam"                   # pacote mapping_slam, rodado do codigo-fonte (PYTHONPATH)
LOC_PY_DIR="$SLAM_PKG/mapping_slam"      # troca_v2.py, pose_util.py
PIPE="$M/src/pipeline/autonomous_vehicle"
WAIT_S=20

MODO=""
MAP_LUA_ARG=""
BAG_DIR="$M/runs/20261107_145701/bag"
while [ $# -gt 0 ]; do
  case "$1" in
    --modo|--lua)
      [ $# -ge 2 ] || { echo "ERRO: $1 precisa de um valor"; exit 1; }
      if [ "$1" = --modo ]; then MODO="$2"; else MAP_LUA_ARG="$2"; fi
      shift 2;;
    -h|--help) sed -n 2,18p "$0"; exit 0;;
    *) BAG_DIR="$1"; shift;;
  esac
done
[ "$MODO" = a ] || [ "$MODO" = b ] || { echo "ERRO: informe --modo a ou --modo b"; exit 1; }
BAG_DIR="$(cd "$BAG_DIR" 2>/dev/null && pwd)" || { echo "ERRO: bag nao encontrado"; exit 1; }
[ -f "$BAG_DIR/metadata.yaml" ] || { echo "ERRO: $BAG_DIR/metadata.yaml nao encontrado"; exit 1; }
RUN_ID="$(basename "$(dirname "$BAG_DIR")")"
MAP_DIR="$CONFIG_DIR"
MAP_BASE="fsds_cartographer.lua"
LUA_TAG=""
if [ -n "$MAP_LUA_ARG" ]; then
  [ "$MODO" = b ] || { echo "ERRO: --lua so vale no modo b (no modo a o no recarregado usa o lua da v1)"; exit 1; }
  case "$MAP_LUA_ARG" in /*) MAP_LUA_PATH="$MAP_LUA_ARG";; *) MAP_LUA_PATH="$CONFIG_DIR/$MAP_LUA_ARG";; esac
  [ -f "$MAP_LUA_PATH" ] || { echo "ERRO: lua $MAP_LUA_PATH nao encontrado"; exit 1; }
  MAP_DIR="$(cd "$(dirname "$MAP_LUA_PATH")" && pwd)"
  MAP_BASE="$(basename "$MAP_LUA_PATH")"
  LUA_TAG="_${MAP_BASE%.lua}"
fi
LOC_LUA="$CONFIG_DIR/fsds_cartographer_localization.lua"
for f in "$MAP_DIR/$MAP_BASE" "$LOC_LUA" "$REPLAY_DIR/static_tf_replay.py" \
         "$LOC_PY_DIR/pose_util.py" "$LOC_PY_DIR/troca_v2.py"; do
  [ -f "$f" ] || { echo "ERRO: $f nao encontrado"; exit 1; }
done

# --- ambiente ROS2: igual ao rodar_replay.sh ---
ROS_SETUP=/opt/ros/humble/setup.bash
if [ -z "$ROS_DISTRO" ]; then
  [ -f "$ROS_SETUP" ] || { echo "ERRO: $ROS_SETUP nao encontrado"; exit 1; }
  source "$ROS_SETUP"
fi
# binario direto (nao `ros2 run`, que cria um processo filho): o $! precisa ser
# o PID do proprio cartographer_node para o SIGKILL do modo a.
CARTO_BIN="$(ros2 pkg prefix cartographer_ros)/lib/cartographer_ros/cartographer_node"
[ -x "$CARTO_BIN" ] || { echo "ERRO: $CARTO_BIN nao encontrado"; exit 1; }
echo "=== ROS2 $ROS_DISTRO carregado ==="

export MAPPING_RUN_DIR="$M/runs/v2_${MODO}_${RUN_ID}_$(date +%Y%m%d_%H%M%S)${LUA_TAG}"
OUT="$MAPPING_RUN_DIR"
mkdir -p "$OUT"
cp "$MAP_DIR/$MAP_BASE" "$LOC_LUA" "$OUT/"
echo "=== RUN_DIR: $OUT  (modo $MODO, lua de mapeamento $MAP_DIR/$MAP_BASE, bag $BAG_DIR) ==="

PATTERNS=(
  "cartographer_occupancy_grid_node"
  "cartographer_node"
  "mapping_slam.troca_v2"
  "localizacao/troca_v2.py"   # caminho antigo (antes dos pacotes, Fase 6): so sobras
  "replay/static_tf_replay.py"
  "autonomous_vehicle.odom2d"
  "autonomous_vehicle.cloud_leveler"
  "replay/odom_tf_replay.py"
  "monitores/loop_monitor.py"
  "ros2 bag record.*v2_tf"
  "ros2 bag play"      # generico de proposito (licao da v1: player de outro bag sobrando)
)

any_alive() {
  for p in "${PATTERNS[@]}"; do pgrep -f "$p" >/dev/null && return 0; done
  return 1
}

kill_pipeline() {
  for p in "${PATTERNS[@]}"; do pkill -INT -f "$p" 2>/dev/null; done
  local t=0
  while any_alive && [ $t -lt $((WAIT_S * 10)) ]; do sleep 0.1; t=$((t + 1)); done
  local killed=0
  for p in "${PATTERNS[@]}"; do
    if pgrep -f "$p" >/dev/null; then
      echo "AVISO: '$p' nao encerrou em ${WAIT_S} s com SIGINT -- enviando SIGKILL"
      pkill -KILL -f "$p" 2>/dev/null
      killed=1
    fi
  done
  if [ $killed = 1 ]; then
    sleep 1
    for p in "${PATTERNS[@]}"; do
      pgrep -af "$p" | sed "s/^/ERRO: sobrou processo apos SIGKILL: /"
    done
  fi
}

echo "=== Encerrando sobras de execucoes anteriores ==="
any_alive && { kill_pipeline; echo "(sobras encerradas)"; }

cleanup() {
  trap - EXIT INT TERM
  echo "=== Encerrando tudo (inclusive o ros2 bag play) ==="
  kill_pipeline
  if any_alive; then
    echo "ERRO: ainda ha processos vivos -- confira com: pgrep -af 'ros2 bag|cartographer'"
  else
    echo "Todos os processos encerrados."
  fi
  [ -f "$OUT/V2_ERROR" ] && echo "TROCA FALHOU: $(cat "$OUT/V2_ERROR")"
  echo "Saidas em $OUT"
}
trap cleanup EXIT
trap 'cleanup; exit 130' INT TERM

die() { echo "ERRO: $*"; exit 1; }

# vivo = existe e nao e zumbi (o cartographer_node e filho direto deste script)
alive() {
  local st; st=$(ps -o stat= -p "$1" 2>/dev/null)
  [ -n "$st" ] && [ "${st:0:1}" != Z ]
}

check_carto() {
  alive "$CARTO_PID" || die "cartographer_node (PID $CARTO_PID) morreu -- ver as ultimas linhas de $CARTO_LOG
$(tail -n 5 "$CARTO_LOG" 2>/dev/null)"
}

# wait_file <arquivo> <descricao>: ate WAIT_S, abortando se aparecer V2_ERROR
# ou se o troca_v2.py morrer.
wait_file() {
  local t=0
  while [ ! -f "$1" ]; do
    [ -f "$OUT/V2_ERROR" ] && die "troca_v2.py: $(cat "$OUT/V2_ERROR")"
    kill -0 "$TROCA_PID" 2>/dev/null || die "troca_v2.py morreu esperando $2 (ver $OUT/troca_v2.log)"
    check_carto
    [ $t -ge $((WAIT_S * 10)) ] && die "$2 nao aconteceu em ${WAIT_S} s"
    sleep 0.1; t=$((t + 1))
  done
}

start_carto_mapping() {
  "$CARTO_BIN" \
      -configuration_directory "$MAP_DIR" \
      -configuration_basename "$MAP_BASE" \
      --ros-args \
      --remap odom:=/v2/odom_2d \
      --remap points2:=/v2/points_level \
      --remap imu:=/imu/data \
      -p use_sim_time:=true \
      > "$OUT/cartographer.log" 2>&1 &
  CARTO_PID=$!
  CARTO_LOG="$OUT/cartographer.log"
}

start_carto_localization() {
  "$CARTO_BIN" \
      -configuration_directory "$CONFIG_DIR" \
      -configuration_basename fsds_cartographer_localization.lua \
      -load_state_filename "$OUT/mapa_v2.pbstream" \
      -load_frozen_state=true \
      -start_trajectory_with_default_topics=false \
      --ros-args \
      --remap odom:=/v2/odom_2d \
      --remap points2:=/v2/points_level \
      --remap imu:=/imu/data \
      -p use_sim_time:=true \
      > "$OUT/cartographer_loc.log" 2>&1 &
  CARTO_PID=$!
  CARTO_LOG="$OUT/cartographer_loc.log"
}

# modo a: mata o no antigo (SIGKILL: o estado ja esta no .pbstream e o SIGINT
# rodaria FinishAllTrajectories + RunFinalOptimization, node_main.cc:70-71) e
# sobe o novo carregando o mapa congelado.
restart_carto() {
  echo "=== [modo a] reiniciando o cartographer_node com o mapa congelado ==="
  [ -f "$OUT/mapa_v2.pbstream" ] || die "RESTART_REQUEST sem $OUT/mapa_v2.pbstream"
  local t_req; t_req=$(date +%s.%N)
  kill -KILL "$CARTO_PID" 2>/dev/null
  local t=0
  while true; do
    local st; st=$(ps -o stat= -p "$CARTO_PID" 2>/dev/null)
    [ -z "$st" ] || [ "${st:0:1}" = Z ] && break
    [ $t -ge $((WAIT_S * 10)) ] && die "cartographer_node antigo (PID $CARTO_PID) nao morreu em ${WAIT_S} s apos SIGKILL"
    sleep 0.1; t=$((t + 1))
  done
  wait "$CARTO_PID" 2>/dev/null
  start_carto_localization
  local t_new; t_new=$(date +%s.%N)
  echo "{\"ev\":\"restart\",\"t_wall_request\":$t_req,\"t_wall_novo_no\":$t_new,\"pid_novo\":$CARTO_PID}" \
      >> "$OUT/restart.jsonl"
  touch "$OUT/RESTARTED"
}

echo "=== odom_tf_replay / odom2d / cloud_leveler / static_tf_replay ==="
python3 "$REPLAY_DIR/odom_tf_replay.py" --ros-args -p use_sim_time:=true \
    > "$OUT/odom_tf_replay.log" 2>&1 &
# mesmos YAML do run ao vivo (config/ de cada pacote, no codigo-fonte)
PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.odom2d import main; main()" \
    --ros-args --params-file "$PIPE/config/odom2d.yaml" -p use_sim_time:=true > "$OUT/odom2d.log" 2>&1 &
PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.cloud_leveler import main; main()" \
    --ros-args --params-file "$PIPE/config/cloud_leveler.yaml" -p in_topic:=fsdsLidar3D -p use_sim_time:=true \
    > "$OUT/cloud_leveler.log" 2>&1 &
# TFs estaticas do bag inteiro, num unico StaticTransformBroadcaster: um no que
# nasce no meio do bag (o cartographer novo do modo a) nao recebe com certeza
# todas pelo transient_local de profundidade 1 do /tf_static do player.
python3 "$REPLAY_DIR/static_tf_replay.py" --ros-args -p use_sim_time:=true -p bag_dir:="$BAG_DIR" \
    > "$OUT/static_tf_replay.log" 2>&1 &

echo "=== Cartographer (lua ORIGINAL, le /v2/points_level e /v2/odom_2d da porta) ==="
start_carto_mapping

echo "=== cartographer_occupancy_grid_node / loop_monitor / gravacao de /tf ==="
ros2 run cartographer_ros cartographer_occupancy_grid_node --resolution 0.05 \
    --ros-args -p use_sim_time:=true > "$OUT/occupancy_grid.log" 2>&1 &
python3 "$SCRIPT_DIR/monitores/loop_monitor.py" --ros-args -p use_sim_time:=true \
    > "$OUT/loop_monitor.log" 2>&1 &
ros2 bag record -o "$OUT/v2_tf" /tf /tracked_pose \
    < /dev/null > "$OUT/tf_record.log" 2>&1 &

echo "=== troca_v2.py (modo $MODO) ==="
PYTHONPATH="$SLAM_PKG:$PYTHONPATH" python3 -c "from mapping_slam.troca_v2 import main; main()" \
    --ros-args --params-file "$SLAM_PKG/config/troca_v2.yaml" -p use_sim_time:=true \
    -p modo:="$MODO" -p out_dir:="$OUT" \
    -p loc_config_dir:="$CONFIG_DIR" -p loc_config_basename:=fsds_cartographer_localization.lua \
    > "$OUT/troca_v2.log" 2>&1 &
TROCA_PID=$!

echo "=== esperando a porta ficar pronta (cartographer assinando /v2/*) ==="
wait_file "$OUT/V2_READY" "cartographer_node assinar a porta (V2_READY)"

echo "=== ros2 bag play ($BAG_DIR) -- inteiro, sem pausa ==="
ros2 bag play "$BAG_DIR" --clock --rate 1.0 \
    --qos-profile-overrides-path "$REPLAY_DIR/qos_overrides.yaml" \
    --topics /fsdsLidar3D /imu/odometry /imu/data /imu/velocity /imu/nav_sat_fix \
             /sbg_mock/odom_in_world /gt/odom /gt/cones /lidar_node/cones /fsdsCones /tf_static \
    < /dev/null > "$OUT/bag_play.log" 2>&1 &
BAG_PID=$!

echo "=== tocando; a troca acontece sozinha depois da 3a volta (acompanhe $OUT/troca_v2.log) ==="
RESTART_DONE=0
SWITCH_SEEN=0
while kill -0 "$BAG_PID" 2>/dev/null; do
  [ -f "$OUT/V2_ERROR" ] && die "troca_v2.py: $(cat "$OUT/V2_ERROR")"
  kill -0 "$TROCA_PID" 2>/dev/null || die "troca_v2.py morreu (ver $OUT/troca_v2.log)"
  # o reinicio do modo a e sincrono (restart_carto, abaixo), entao aqui o
  # CARTO_PID sempre e o no vigente
  check_carto
  if [ "$MODO" = a ] && [ $RESTART_DONE = 0 ] && [ -f "$OUT/RESTART_REQUEST" ]; then
    restart_carto
    RESTART_DONE=1
  fi
  if [ $SWITCH_SEEN = 0 ] && [ -f "$OUT/V2_SWITCH_DONE" ]; then
    echo "=== troca concluida -- localizacao pura ate o fim do bag ==="
    SWITCH_SEEN=1
  fi
  sleep 0.1
done
wait "$BAG_PID"
echo "=== bag terminou ==="

[ -f "$OUT/V2_SWITCH_DONE" ] || die "o bag terminou sem a troca acontecer (ver $OUT/troca_v2.log e eventos_v2.jsonl)"
touch "$OUT/BAG_ENDED"
wait_file "$OUT/FINAL_DONE" "consulta final da trajetoria 0 (FINAL_DONE)"
echo "=== consulta final da trajetoria 0 registrada ==="
exit 0
