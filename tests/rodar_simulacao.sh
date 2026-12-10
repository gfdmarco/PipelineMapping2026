#!/bin/bash
# rodar_simulacao.sh -- sobe o pipeline completo de SLAM no FSDS com telemetria.
#
# Pre-requisito: FSDS aberto (mapa carregado). O source do ROS2 (humble) e
# feito aqui mesmo.
#
# Localizacao pura (A10 v2, modo b, janela 2,5 m) e o comportamento padrao: mapeia
# as voltas 1-3, troca sozinho para localizacao pura e localiza ate o fim
# (mapping_slam.troca_v2, em src/slam; ver o src/slam/README.md). Se a troca abortar antes
# do finish, avisa e segue mapeando. A antiga opcao --localizacao nao existe mais.
#
# Uso:
#   ./rodar_simulacao.sh              -> bridge + Cartographer + loop_monitor + viz + CarNode + map_viewer + rosbag
#   ./rodar_simulacao.sh --no-car     -> sem CarNode (dirige voce, ou so para olhar o SLAM)
#   ./rodar_simulacao.sh --no-viewer  -> sem matplotlib (rodadas longas)
#   ./rodar_simulacao.sh --no-bag     -> sem gravar rosbag (a gravacao ocupa ~0,5 MB/s)
#   ./rodar_simulacao.sh --mapa TrainingMap -> nome do mapa aberto no FSDS (vai para o
#                            parametro 'mapa' do CarNode). Validos: TrainingMap,
#                            CompetitionMapTestday1..3, CompetitionMap1..3, CustomMap.
#                            Sem --mapa: desconhecido
#   ./rodar_simulacao.sh --params <yaml> -> parametros do planejador (planner.*) do CarNode
#                            (padrao: src/pipeline/autonomous_vehicle/config/planner_sim.yaml;
#                            copiado para o run). Lidos so na subida do CarNode
#   INS_ERROR=gt ./rodar_simulacao.sh    -> INS perfeita (depuracao)
#   INS_ERROR=drift ./rodar_simulacao.sh -> odometria com deriva antiga (comparar com runs ate 22/10)
#   (default INS_ERROR=ins: erros do SBG Ellipse2-D; ODOM_MODE ainda e aceito)
#
# INS: o sbg_mock.py faz o papel do driver do SBG Ellipse2-D (mesmos topicos
# /imu/*, mesma TF odom->base_link, mesmo YAML do driver: sbg_mock.yaml). No
# carro, troque o sbg_mock pelo sbg_device e nada mais muda.
#
# Tudo grava em <raiz>/runs/<data_hora>/ (*.jsonl, *.log e o rosbag em
# bag/, com os mesmos topicos do bag_volta_gt para o replay offline). No fim:
#   python3 analysis/analyze_runs.py ../runs/<data_hora>

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MAPPING_ROOT="$(dirname "$SCRIPT_DIR")"
export MAPPING_ENGINE_DIR="${MAPPING_ENGINE_DIR:-$(dirname "$MAPPING_ROOT")/mapping_engine}"
M="$MAPPING_ROOT"
CONFIG_DIR="$M/src/slam/config"          # lua de mapeamento (janela25) e de localizacao
# Pacotes mapping_simulacao (ponte do FSDS, sbg_mock) e mapping_slam (troca_v2) rodam
# do codigo-fonte, pelo PYTHONPATH, como o autonomous_vehicle (sem colcon build)
SIM_PKG="$M/src/simulacao"
SBG_YAML="$SIM_PKG/config/sbg_mock.yaml"
INS_ERROR=${INS_ERROR:-${ODOM_MODE:-ins}}
PIPE="$M/src/pipeline/autonomous_vehicle"
# A10 v2 (localizacao pura, sempre)
SLAM_PKG="$M/src/slam"
LOC_PY_DIR="$SLAM_PKG/mapping_slam"      # troca_v2.py, svc_util_mt.py, pose_util.py
V2_MAP_LUA="fsds_cartographer_janela25.lua"
V2_LOC_LUA="fsds_cartographer_localization.lua"

RUN_CAR=1; RUN_VIEWER=1; RUN_BAG=1
PARAMS="$PIPE/config/planner_sim.yaml"   # parametros planner.* do CarNode
MAPA="desconhecido"; MAPA_DADO=0
MAPAS_VALIDOS="TrainingMap CompetitionMapTestday1 CompetitionMapTestday2 CompetitionMapTestday3 CompetitionMap1 CompetitionMap2 CompetitionMap3 CustomMap"
uso() {     # o bloco "Uso:" do cabecalho deste script
  sed -n '/^# Uso:/,/^#$/p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}
valor() {   # opcao com valor: $1 = opcao, $2 = valor (nao pode faltar nem ser outra opcao)
  if [ -z "$2" ] || [ "${2#--}" != "$2" ]; then
    echo "ERRO: $1 precisa de um valor"; exit 1
  fi
}
while [ $# -gt 0 ]; do
  case "$1" in
    --no-car) RUN_CAR=0;;
    --no-viewer) RUN_VIEWER=0;;
    --no-bag) RUN_BAG=0;;
    --localizacao)
      echo "ERRO: --localizacao nao existe mais: a troca para localizacao pura (A10 v2) agora e o padrao. Rode sem a opcao."
      exit 1;;
    --params) valor "$1" "$2"; PARAMS="$2"; shift;;
    --mapa) valor "$1" "$2"; MAPA="$2"; MAPA_DADO=1; shift;;
    *) echo "ERRO: opcao desconhecida: $1"; uso; exit 1;;
  esac
  shift
done
if [ $MAPA_DADO = 1 ] && ! [[ " $MAPAS_VALIDOS " == *" $MAPA "* ]]; then
  echo "ERRO: --mapa '$MAPA' invalido. Validos: $MAPAS_VALIDOS"; exit 1
fi
[ -f "$PARAMS" ] || { echo "ERRO: --params: $PARAMS nao encontrado"; exit 1; }
PARAMS="$(realpath "$PARAMS")"
# valida o YAML ANTES de subir o pipeline: o CarNode sobe em segundo plano e, se
# morresse na subida, o resto do run seguiria com o carro parado. Mesmas regras do
# tests/unitarios/test_planner_yaml.py + o __post_init__ do PlannerParams. Sem ROS.
PYTHONPATH="$PIPE" python3 - "$PARAMS" <<'PYEOF' || { echo "ERRO: --params: $PARAMS invalido (acima)"; exit 1; }
import dataclasses, sys, yaml
from autonomous_vehicle.planner_params import PlannerParams
doc = yaml.safe_load(open(sys.argv[1])) or {}
planner = {}
for no in ("/**", "CarNode", "/CarNode"):       # chaves que o ROS aplica ao /CarNode
    planner.update(((doc.get(no) or {}).get("ros__parameters") or {}).get("planner") or {})
campos = {f.name for f in dataclasses.fields(PlannerParams)}
erros = [f"chave desconhecida planner.{k}" for k in sorted(set(planner) - campos)]
erros += [f"planner.{k}: {v!r} nao e float (escreva com ponto decimal)"
          for k, v in planner.items() if k in campos and type(v) is not float]
if not erros:
    try:
        print("planejador:", PlannerParams(**planner))
    except ValueError as e:
        erros.append(str(e))
for e in erros:
    print("  " + e)
sys.exit(1 if erros else 0)
PYEOF
echo "=== mapa: $MAPA | params do planejador: $PARAMS ==="

# --- ambiente ROS2: dispensa o source manual em cada terminal ---
ROS_SETUP=/opt/ros/humble/setup.bash
if [ -z "$ROS_DISTRO" ]; then
  [ -f "$ROS_SETUP" ] || { echo "ERRO: $ROS_SETUP nao encontrado"; exit 1; }
  source "$ROS_SETUP"
fi
echo "=== ROS2 $ROS_DISTRO carregado ==="

# --- mapping_engine: biblioteca fsds e modelo YOLO ---
for f in "$MAPPING_ENGINE_DIR/fsds_python/fsds" "$MAPPING_ENGINE_DIR/modelos/best.pt"; do
  [ -e "$f" ] || { echo "ERRO: $f nao encontrado (clone o mapping_engine ao lado do mapping_cartographer e rode o instalar.sh, ou defina MAPPING_ENGINE_DIR)"; exit 1; }
done

for f in "$LOC_PY_DIR/troca_v2.py" "$LOC_PY_DIR/svc_util_mt.py" "$CONFIG_DIR/$V2_MAP_LUA" \
         "$CONFIG_DIR/$V2_LOC_LUA" "$LOC_PY_DIR/pose_util.py"; do
  [ -f "$f" ] || { echo "ERRO: a localizacao pura (A10 v2) precisa de $f"; exit 1; }
done

# codigo do run (vai para o run_start do CarNode): um run com mudanca nao
# commitada nao e reproduzivel pelo commit. runs/ esta no .gitignore, entao criar
# o run nao suja o status. Fora de um repo git: commit "desconhecido" e DIRTY vazio.
MAPPING_COMMIT=$(git -C "$M" rev-parse --short HEAD 2>/dev/null)
if [ -n "$MAPPING_COMMIT" ]; then
  MAPPING_DIRTY=$([ -n "$(git -C "$M" status --porcelain)" ] && echo 1 || echo 0)
else
  MAPPING_COMMIT="desconhecido"; MAPPING_DIRTY=""
fi
export MAPPING_COMMIT MAPPING_DIRTY
echo "=== codigo: $MAPPING_COMMIT (alterado: ${MAPPING_DIRTY:-?}) ==="

export MAPPING_RUN_DIR="$M/runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAPPING_RUN_DIR"
echo "$MAPPING_RUN_DIR" > "$M/runs/CURRENT"      # outros terminais caem na mesma pasta
cp "$SBG_YAML" "$MAPPING_RUN_DIR/"                            # idem para a INS
[ $RUN_CAR = 1 ] && cp "$PARAMS" "$MAPPING_RUN_DIR/"          # idem para o planejador
cp "$CONFIG_DIR/$V2_MAP_LUA" "$CONFIG_DIR/$V2_LOC_LUA" "$MAPPING_RUN_DIR/"   # os lua que valem neste run
echo "=== RUN_DIR: $MAPPING_RUN_DIR ==="

# Processos do pipeline. `ros2 run` abre o no como processo FILHO: matar so o
# `ros2 run` deixava o cartographer_node vivo, e cada run antigo continuava
# publicando a TF map->odom junto com o novo (a "teia de aranha" no viewer).
PATTERNS=(
  "cartographer_node"
  "static_transform_publisher.*lidar_link"
  "static_transform_publisher.*imu_link"
  "mapping_simulacao.main"
  "mapping_simulacao.sbg_mock"
  "simulacao/main.py"         # caminho antigo (antes dos pacotes, Fase 6): so sobras de runs antigos
  "simulacao/sbg_mock.py"     # idem
  "autonomous_vehicle.odom2d"
  "autonomous_vehicle.cloud_leveler"
  "monitores/loop_monitor.py"
  "monitores/viz_node.py"
  "monitores/map_viewer.py"
  "autonomous_vehicle.carNode"
  "mapping_slam.troca_v2"
  "localizacao/troca_v2.py"   # caminho antigo: so sobras de runs antigos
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

# --- A10 v2 (localizacao pura) ---
TROCA_PID=""; VIGIA_PID=""
# vivo = existe e nao e zumbi
proc_vivo() { [ -n "$1" ] && [ -e "/proc/$1" ] && ! grep -q '^[^)]*) Z' "/proc/$1/stat" 2>/dev/null; }
# Vigia: V2_ERROR (falha depois do finish) ou troca_v2.py morto (sem a porta o
# Cartographer fica sem dados) -> freia o carro: SIGINT no CarNode, cujo
# finally aplica brake=1.0 (o FSDS mantem o ultimo comando). O resto do
# pipeline e o bag seguem, para diagnostico. V2_ABORTADA = troca abortada
# antes do finish: so avisa (o run segue mapeando, sem localizacao pura).
vigia_a10() {
  local avisou=0
  while true; do
    [ -f "$MAPPING_RUN_DIR/ENCERRANDO" ] && return
    if [ -f "$MAPPING_RUN_DIR/V2_ERROR" ] || ! proc_vivo "$TROCA_PID"; then
      [ -f "$MAPPING_RUN_DIR/ENCERRANDO" ] && return
      echo ""
      echo "############################################################"
      if [ -f "$MAPPING_RUN_DIR/V2_ERROR" ]; then
        echo "ERRO A10: $(cat "$MAPPING_RUN_DIR/V2_ERROR")"
      else
        echo "ERRO A10: troca_v2.py morreu (sem a porta o Cartographer fica sem dados)"
      fi
      echo "Freando o carro (SIGINT no CarNode -> brake=1.0). Logs: $MAPPING_RUN_DIR/troca_v2.log, eventos_v2.jsonl"
      echo "O resto do pipeline e o bag continuam; Ctrl+C (ou feche o viewer) para encerrar."
      echo "############################################################"
      pkill -INT -f "autonomous_vehicle.carNode" 2>/dev/null
      return
    fi
    if [ $avisou = 0 ] && [ -f "$MAPPING_RUN_DIR/V2_ABORTADA" ]; then
      echo "AVISO A10: troca abortada antes do finish ($(cat "$MAPPING_RUN_DIR/V2_ABORTADA")); segue MAPEANDO (sem localizacao pura)"
      avisou=1
    fi
    sleep 0.2
  done
}

cleanup() {
  trap - EXIT INT TERM
  echo "Encerrando..."
  touch "$MAPPING_RUN_DIR/ENCERRANDO"             # o vigia nao confunde o encerramento com falha
  [ -n "$VIGIA_PID" ] && kill "$VIGIA_PID" 2>/dev/null
  if proc_vivo "$TROCA_PID" && [ -f "$MAPPING_RUN_DIR/V2_SWITCH_DONE" ]; then
    touch "$MAPPING_RUN_DIR/BAG_ENDED"            # consulta final do deslocamento da trajetoria 0
    for _ in $(seq 1 25); do [ -f "$MAPPING_RUN_DIR/FINAL_DONE" ] && break; sleep 0.2; done
    [ -f "$MAPPING_RUN_DIR/FINAL_DONE" ] || echo "(consulta final da trajetoria 0 nao terminou em 5 s)"
  fi
  stop_bag
  kill_pipeline
  echo "Logs em $MAPPING_RUN_DIR"
  [ $RUN_BAG = 1 ] && echo "Rosbag em $MAPPING_RUN_DIR/bag"
  echo "Analise: python3 $SCRIPT_DIR/analysis/analyze_runs.py $MAPPING_RUN_DIR"
}
# INT/TERM: cleanup e SAIR. So "cleanup" fazia o script seguir de onde estava: um
# sinal na espera da INS (comando em primeiro plano) rodava o cleanup e depois subia
# o resto do pipeline, inclusive um rosbag num grupo proprio que ninguem fechava
trap cleanup EXIT
trap 'cleanup; exit 130' INT
trap 'cleanup; exit 143' TERM

echo "=== TF base_link -> lidar_link (Lidar1 do settings.json: x=0.45 z=0.55) ==="
ros2 run tf2_ros static_transform_publisher \
    --x 0.45 --y 0 --z 0.55 --roll 0 --pitch 0 --yaw 0 \
    --frame-id base_link --child-frame-id lidar_link &

echo "=== TF base_link -> imu_link (identidade: a TF odom->base_link da INS ja e no ponto da IMU) ==="
ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
    --frame-id base_link --child-frame-id imu_link &

echo "=== Bridge FSDS (LiDAR, cones, ground truth) ==="
PYTHONPATH="$SIM_PKG:$PIPE:$PYTHONPATH" python3 -c "from mapping_simulacao.main import main; main()" \
    > >(tee "$MAPPING_RUN_DIR/bridge.log") 2>&1 &
sleep 4   # YOLO carregando (e o reset do carro na largada, antes do 1o fix da INS)

echo "=== INS: sbg_mock (SBG Ellipse2-D, erro=$INS_ERROR) ==="
PYTHONPATH="$SIM_PKG:$PIPE:$PYTHONPATH" python3 -c "from mapping_simulacao.sbg_mock import main; main()" \
    --ros-args --params-file "$SBG_YAML" -p mock.error_model:=$INS_ERROR \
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

echo "=== Cartographer (A10 v2: $V2_MAP_LUA, le /v2/* da porta do troca_v2.py) ==="
ros2 run cartographer_ros cartographer_node \
    --configuration_directory "$CONFIG_DIR" \
    --configuration_basename "$V2_MAP_LUA" \
    --ros-args \
    --remap odom:=/v2/odom_2d \
    --remap points2:=/v2/points_level \
    --remap imu:=/imu/data \
    > "$MAPPING_RUN_DIR/cartographer.log" 2>&1 &

# sem CarNode nao ha /mapping/lap_closed: a troca decide so pelos cruzamentos
ESPERAR_CARNODE=3; [ $RUN_CAR = 1 ] || ESPERAR_CARNODE=0
echo "=== A10 v2: troca_v2.py (porta /mapping/* -> /v2/*; troca depois da volta 3, esperar_voltas_carnode=$ESPERAR_CARNODE) ==="
PYTHONPATH="$SLAM_PKG:$PYTHONPATH" python3 -c "from mapping_slam.troca_v2 import main; main()" --ros-args \
    -p modo:=b -p out_dir:="$MAPPING_RUN_DIR" \
    -p loc_config_dir:="$CONFIG_DIR" -p loc_config_basename:="$V2_LOC_LUA" \
    -p ao_vivo:=true -p troca_max_s:=1.0 -p esperar_voltas_carnode:=$ESPERAR_CARNODE \
    > "$MAPPING_RUN_DIR/troca_v2.log" 2>&1 &
TROCA_PID=$!
vigia_a10 &
VIGIA_PID=$!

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
python3 "$SCRIPT_DIR/monitores/loop_monitor.py" > >(tee "$MAPPING_RUN_DIR/loop_monitor.log") 2>&1 &

echo "=== viz_node (RViz) ==="
python3 "$SCRIPT_DIR/monitores/viz_node.py" > "$MAPPING_RUN_DIR/viz.log" 2>&1 &

if [ $RUN_CAR = 1 ]; then
  echo "=== CarNode ==="
  PYTHONPATH="$PIPE:$PYTHONPATH" python3 -c "from autonomous_vehicle.carNode import main; main()" \
      --ros-args --params-file "$PARAMS" -p mapa:="$MAPA" \
      > >(tee "$MAPPING_RUN_DIR/carnode.log") 2>&1 &
  fi

if [ $RUN_VIEWER = 1 ]; then
  echo "=== map_viewer (feche a janela para encerrar) ==="
  python3 "$SCRIPT_DIR/monitores/map_viewer.py"
else
  echo "=== rodando sem viewer: Ctrl+C para encerrar ==="
  wait
fi
