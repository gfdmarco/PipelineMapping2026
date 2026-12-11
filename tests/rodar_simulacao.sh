#!/bin/bash
# rodar_simulacao.sh -- sobe o pipeline completo de SLAM no FSDS com telemetria.
#
# Pre-requisitos: FSDS aberto (mapa carregado) e o workspace compilado na raiz do
# mapping_cartographer (colcon build --symlink-install). O source do ROS2 (humble) e
# do install/ e feito aqui mesmo.
#
# Desde a Fase 6 (item 3) os nos sobem pelo launch: ros2 launch mapping_simulacao
# sim.launch.py (src/simulacao/launch/). Este script valida as opcoes, confere que o
# install esta em dia com o codigo-fonte, cria o run, chama o launch e faz o
# encerramento ordenado (consulta final da trajetoria 0 antes do SIGINT).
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
#   ./rodar_simulacao.sh --params <yaml> -> parametros do CarNode (planner.* e os de ajuste do no)
#                            (padrao: src/pipeline/autonomous_vehicle/config/planner_sim.yaml;
#                            copiado para o run). Lidos so na subida do CarNode
#   INS_ERROR=gt ./rodar_simulacao.sh    -> INS perfeita (depuracao)
#   INS_ERROR=drift ./rodar_simulacao.sh -> odometria com deriva antiga (comparar com runs ate 22/10)
#   (default INS_ERROR=ins: erros do SBG Ellipse2-D; ODOM_MODE ainda e aceito)
#
# INS: o sbg_mock faz o papel do driver do SBG Ellipse2-D (mesmos topicos
# /imu/*, mesma TF odom->base_link, mesmo YAML do driver: sbg_mock.yaml). No
# carro, troque o sbg_mock pelo sbg_device e nada mais muda.
#
# Tudo grava em <raiz>/runs/<data_hora>/ (*.jsonl, o rosbag em bag/, com os mesmos
# topicos do bag_volta_gt para o replay offline, e os logs do launch em ros_log/;
# <nome>.log de cada no e um symlink para o log dele la). No fim:
#   python3 analysis/analyze_runs.py ../runs/<data_hora>

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MAPPING_ROOT="$(dirname "$SCRIPT_DIR")"
export MAPPING_ENGINE_DIR="${MAPPING_ENGINE_DIR:-$(dirname "$MAPPING_ROOT")/mapping_engine}"
M="$MAPPING_ROOT"
INS_ERROR=${INS_ERROR:-${ODOM_MODE:-ins}}
PIPE="$M/src/pipeline/autonomous_vehicle"

RUN_CAR=1; RUN_VIEWER=1; RUN_BAG=1
PARAMS="$PIPE/config/planner_sim.yaml"   # parametros do CarNode (planner.* e os do no)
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

# --- ambiente ROS2 e o workspace compilado: dispensa o source manual em cada terminal ---
ROS_SETUP=/opt/ros/humble/setup.bash
if [ -z "$ROS_DISTRO" ]; then
  [ -f "$ROS_SETUP" ] || { echo "ERRO: $ROS_SETUP nao encontrado"; exit 1; }
  source "$ROS_SETUP"
fi
[ -f "$M/install/setup.bash" ] || {
  echo "ERRO: $M/install/setup.bash nao encontrado. Compile antes, na raiz:"
  echo "  cd $M && colcon build --symlink-install"; exit 1; }
source "$M/install/setup.bash"
echo "=== ROS2 $ROS_DISTRO + $M/install carregados ==="

# --- o install tem de ser o codigo-fonte de agora: o run grava o commit do src/ e
# rodaria outro codigo. Com --symlink-install os arquivos instalados sao links para
# o src/ e isto sempre passa; sem ele, falha ate o proximo colcon build ---
python3 - "$M" <<'CHECKEOF' || { echo "ERRO: o install nao bate com o codigo-fonte (acima). Rode: cd $M && colcon build --symlink-install"; exit 1; }
import filecmp, os, sys
from ament_index_python.packages import get_package_share_directory
raiz = sys.argv[1]
pacotes = {'autonomous_vehicle': 'src/pipeline/autonomous_vehicle',
           'mapping_slam': 'src/slam', 'mapping_simulacao': 'src/simulacao'}
erros = []
def igual(f, g):
    return os.path.isfile(g) and filecmp.cmp(f, g, shallow=False)
for pkg, rel in pacotes.items():
    src = os.path.join(raiz, rel)
    try:
        inst = os.path.dirname(os.path.realpath(__import__(pkg).__file__))
        share = get_package_share_directory(pkg)
    except Exception as e:  # noqa: BLE001
        erros.append(f"{pkg}: nao instalado ({e})")
        continue
    mod_src = os.path.join(src, pkg)
    for d, _, arqs in os.walk(mod_src):
        for a in arqs:
            f = os.path.join(d, a)
            if a.endswith('.py') and not igual(f, os.path.join(inst, os.path.relpath(f, mod_src))):
                erros.append(f"{os.path.relpath(f, raiz)} desatualizado no install")
    for sub in ('config', 'launch'):
        pasta = os.path.join(src, sub)
        for a in (sorted(os.listdir(pasta)) if os.path.isdir(pasta) else []):
            f = os.path.join(pasta, a)
            if os.path.isfile(f) and not igual(f, os.path.join(share, sub, a)):
                erros.append(f"{os.path.relpath(f, raiz)} desatualizado no install")
for e in erros:
    print("  " + e)
sys.exit(1 if erros else 0)
CHECKEOF

# --- mapping_engine: biblioteca fsds e modelo YOLO ---
for f in "$MAPPING_ENGINE_DIR/fsds_python/fsds" "$MAPPING_ENGINE_DIR/modelos/best.pt"; do
  [ -e "$f" ] || { echo "ERRO: $f nao encontrado (clone o mapping_engine ao lado do mapping_cartographer e rode o instalar.sh, ou defina MAPPING_ENGINE_DIR)"; exit 1; }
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

# Processos do pipeline: o launch e os nos que ele sobe (executaveis instalados em
# lib/<pacote>/). Servem para encerrar sobras de um run anterior e, no fim, o que o
# launch nao tiver encerrado. Um cartographer_node sobrando publica a TF map->odom
# junto com o novo (a "teia de aranha" no viewer). Ancorados no executavel (^...):
# um padrao solto ("cartographer_node") casa com qualquer linha de comando que so
# cite o nome (um grep, um tail, o shell de quem chamou) e o pkill mata esse processo.
PY='^[^ ]*python3[.0-9]* [^ ]*'
PATTERNS=(
  "${PY}/bin/ros2 launch mapping_simulacao sim\.launch\.py"
  "^[^ ]*/lib/cartographer_ros/cartographer_node( |$)"
  "^[^ ]*/lib/tf2_ros/static_transform_publisher .*(lidar_link|imu_link)"
  "${PY}/lib/mapping_simulacao/(fsds_bridge|sbg_mock)( |$)"
  "${PY}/lib/autonomous_vehicle/(CarNode|odom2d|cloud_leveler)( |$)"
  "${PY}/lib/mapping_slam/(troca_v2|esperar_topico|fim_troca)( |$)"
  "${PY}/tests/monitores/(loop_monitor|viz_node|map_viewer)\.py"
  "${PY}/bin/ros2 bag record -o $M/runs/"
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

# o launch tambem grava o CURRENT; aqui ele vem antes, porque o rodar_lote.sh acha o
# run por ele
export MAPPING_RUN_DIR="$M/runs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAPPING_RUN_DIR"
echo "$MAPPING_RUN_DIR" > "$M/runs/CURRENT"      # outros terminais caem na mesma pasta
echo "=== RUN_DIR: $MAPPING_RUN_DIR (os configs do run sao copiados pelo launch) ==="

# vivo = existe e nao e zumbi
proc_vivo() { [ -n "$1" ] && [ -e "/proc/$1" ] && ! grep -q '^[^)]*) Z' "/proc/$1/stat" 2>/dev/null; }

# --- A10 v2 (localizacao pura) ---
# Vigia: V2_ERROR (falha depois do finish) -> freia o carro ja: SIGINT no CarNode,
# cujo finally aplica brake=1.0 (o FSDS mantem o ultimo comando). O troca_v2 sai
# depois do V2_ERROR e o launch encerra o run (no essencial); a morte do troca_v2
# sem V2_ERROR tambem. V2_ABORTADA = troca abortada antes do finish: so avisa (o run
# segue mapeando, sem localizacao pura).
LAUNCH_PID=""; VIGIA_PID=""
vigia_a10() {
  local avisou=0
  while true; do
    [ -f "$MAPPING_RUN_DIR/ENCERRANDO" ] && return
    if [ -f "$MAPPING_RUN_DIR/V2_ERROR" ]; then
      echo ""
      echo "############################################################"
      echo "ERRO A10: $(cat "$MAPPING_RUN_DIR/V2_ERROR")"
      echo "Freando o carro (SIGINT no CarNode -> brake=1.0); o launch encerra o run."
      echo "Logs: $MAPPING_RUN_DIR/troca_v2.log, eventos_v2.jsonl"
      echo "############################################################"
      pkill -INT -f "${PY}/lib/autonomous_vehicle/CarNode( |$)" 2>/dev/null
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
  if proc_vivo "$LAUNCH_PID"; then
    # consulta final da trajetoria 0 ANTES do SIGINT: precisa do Cartographer e do
    # troca_v2 vivos (fechar o viewer ja faz isso dentro do launch)
    ros2 run mapping_slam fim_troca "$MAPPING_RUN_DIR" --timeout 5
    kill -INT "$LAUNCH_PID" 2>/dev/null
    # o launch manda SIGINT em todos; o rosbag tem 15 s para fechar o arquivo
    for _ in $(seq 1 60); do proc_vivo "$LAUNCH_PID" || break; sleep 0.5; done
    if proc_vivo "$LAUNCH_PID"; then
      echo "(launch nao encerrou em 30 s, forcando)"
      kill -KILL -- -"$LAUNCH_PID" 2>/dev/null
    fi
  fi
  kill_pipeline
  [ -f "$MAPPING_RUN_DIR/V2_ERROR" ] && echo "ERRO A10: $(cat "$MAPPING_RUN_DIR/V2_ERROR")"
  echo "Logs em $MAPPING_RUN_DIR"
  [ $RUN_BAG = 1 ] && echo "Rosbag em $MAPPING_RUN_DIR/bag"
  echo "Analise: python3 $SCRIPT_DIR/analysis/analyze_runs.py $MAPPING_RUN_DIR"
}
# INT/TERM: cleanup e SAIR (o rodar_lote.sh encerra o run com SIGTERM)
trap cleanup EXIT
trap 'cleanup; exit 130' INT
trap 'cleanup; exit 143' TERM

tf() { [ "$1" = 1 ] && echo true || echo false; }
if [ $RUN_VIEWER = 1 ]; then echo "=== map_viewer: feche a janela para encerrar ==="
else echo "=== rodando sem viewer: Ctrl+C para encerrar ==="; fi
# set -m: o launch nasce num grupo de processos proprio (pgid = LAUNCH_PID), fora do
# grupo em primeiro plano do terminal: o Ctrl+C so chega a este script, que encerra
# na ordem certa (cleanup). Nao use setsid aqui: com set -m o job ja e lider de
# grupo, o setsid faz fork e o $! deixa de ser o launch.
# env --default-signal=INT: um job em segundo plano de um script nasce IGNORANDO o
# SIGINT, e quando este script e ele mesmo um job em segundo plano (rodar_lote.sh) o
# SIGINT ja chega ignorado e o bash nao consegue restaura-lo. O ros2 launch respeita
# o SIG_IGN herdado: o kill -INT do cleanup nao o encerraria e os nos acabariam no
# KILL (visto no lote de 10/12). O env restaura o padrao no exec (coreutils >= 8.31;
# este script so roda no PC).
# Os logs do launch e dos nos vao para <run>/ros_log/; o PID fica em LAUNCH_PID para
# o caminho forcado do rodar_lote.sh.
export ROS_LOG_DIR="$MAPPING_RUN_DIR/ros_log"
set -m
env --default-signal=INT ros2 launch mapping_simulacao sim.launch.py \
    mapping_root:="$M" run_dir:="$MAPPING_RUN_DIR" mapa:="$MAPA" params:="$PARAMS" \
    ins_error:="$INS_ERROR" carro:=$(tf $RUN_CAR) viewer:=$(tf $RUN_VIEWER) \
    gravar_bag:=$(tf $RUN_BAG) < /dev/null &
LAUNCH_PID=$!
set +m
echo "$LAUNCH_PID" > "$MAPPING_RUN_DIR/LAUNCH_PID"
vigia_a10 &
VIGIA_PID=$!
wait "$LAUNCH_PID"
