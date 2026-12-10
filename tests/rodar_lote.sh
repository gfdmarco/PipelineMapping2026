#!/bin/bash
# rodar_lote.sh -- roda varios mapas do FSDS em sequencia, N voltas cada, e no fim
# junta tudo numa tabela (tests/analysis/tabela_voltas.py). Etapa 4, Fase 2 (baseline).
#
# Para cada mapa: fecha o FSDS que estiver aberto, abre o FSDS direto no mapa
# (sem menu; caminhos dos assets em caminho_mapa), espera a pista carregar, sobe o tests/rodar_simulacao.sh --no-viewer
# --mapa <mapa> (que chama o ros2 launch mapping_simulacao sim.launch.py) e encerra o run
# (como fechar o viewer) quando o referee contar N voltas.
#
# Uso:
#   ./rodar_lote.sh                        -> 7 mapas, 10 voltas (com a troca para
#                                             localizacao pura, padrao do rodar_simulacao.sh)
#   ./rodar_lote.sh --voltas 3 --mapas "TrainingMap CompetitionMap1"   (teste rapido)
#   ./rodar_lote.sh --params <yaml>        -> repassado ao rodar_simulacao.sh
#   ./rodar_lote.sh --no-bag               -> sem rosbag (~0,5 MB/s por run)
#   ./rodar_lote.sh --timeout-volta 240    -> desiste do mapa se passar esse tempo (s)
#                                             sem volta nova (padrao 240; a 1a volta
#                                             ganha +120 s pela subida e pela exploracao)
#   ./rodar_lote.sh --permitir-alterado    -> roda mesmo com a arvore do git suja
#   CUSTOM_MAP_PATH=/abs/pista.csv ./rodar_lote.sh -> inclui o CustomMap
#
# Encerrar no meio: Ctrl+C neste terminal (so neste script). Ele encerra o run atual
# do jeito certo (SIGTERM so no rodar_simulacao.sh -> cleanup), fecha o FSDS e
# ainda monta a tabela com o que ja rodou.
#
# Saida: runs/lote_<data_hora>/ com resumo.tsv (mapa, run, voltas, status, duracao),
# <mapa>.log (saida do rodar_simulacao.sh), fsds_<mapa>.log e voltas.csv.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
M="$(dirname "$SCRIPT_DIR")"
ENGINE="${MAPPING_ENGINE_DIR:-$(dirname "$M")/mapping_engine}"
FSDS_DIR="$ENGINE/fsds-v2.2.0-linux"
# padrao do processo do FSDS para o pkill (o teste usa um caminho proprio, para
# nunca fechar um FSDS de verdade aberto na maquina)
FSDS_BIN_PAT="${FSDS_BIN_PAT:-FSOnline/Binaries/Linux/Blocks}"

MAPAS="TrainingMap CompetitionMapTestday1 CompetitionMapTestday2 CompetitionMapTestday3 CompetitionMap1 CompetitionMap2 CompetitionMap3"
VOLTAS=10; TIMEOUT_VOLTA=240
EXTRA_1A_VOLTA="${EXTRA_1A_VOLTA:-120}"   # s a mais na 1a volta (subida + exploracao)
ESPERA_PISTA_S="${ESPERA_PISTA_S:-180}"   # s para o FSDS abrir a pista
BAG=1; PERMITIR_ALTERADO=0; PARAMS=""

uso() { sed -n '/^# Uso:/,/^#$/p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }
valor() { if [ -z "$2" ] || [ "${2#--}" != "$2" ]; then echo "ERRO: $1 precisa de um valor"; exit 1; fi; }
while [ $# -gt 0 ]; do
  case "$1" in
    --voltas) valor "$1" "$2"; VOLTAS="$2"; shift;;
    --mapas) valor "$1" "$2"; MAPAS="$2"; shift;;
    --params) valor "$1" "$2"
      [ -f "$2" ] || { echo "ERRO: --params: $2 nao encontrado"; exit 1; }
      PARAMS="$(realpath "$2")"; shift;;
    --timeout-volta) valor "$1" "$2"; TIMEOUT_VOLTA="$2"; shift;;
    --no-bag) BAG=0;;
    --permitir-alterado) PERMITIR_ALTERADO=1;;
    -h|--help) uso; exit 0;;
    *) echo "ERRO: opcao desconhecida: $1"; uso; exit 1;;
  esac
  shift
done
[[ "$VOLTAS" =~ ^[1-9][0-9]*$ ]] || { echo "ERRO: --voltas precisa ser inteiro >= 1"; exit 1; }
[[ "$TIMEOUT_VOLTA" =~ ^[1-9][0-9]*$ ]] || { echo "ERRO: --timeout-volta precisa ser inteiro >= 1"; exit 1; }
if [ -n "$CUSTOM_MAP_PATH" ]; then
  [ -f "$CUSTOM_MAP_PATH" ] || { echo "ERRO: CUSTOM_MAP_PATH=$CUSTOM_MAP_PATH nao existe"; exit 1; }
  # absoluto: o FSDS roda de dentro de $FSDS_DIR, onde um caminho relativo nao acha o csv
  CUSTOM_MAP_PATH="$(realpath "$CUSTOM_MAP_PATH")"
  [[ " $MAPAS " == *" CustomMap "* ]] || MAPAS="$MAPAS CustomMap"
elif [[ " $MAPAS " == *" CustomMap "* ]]; then
  echo "ERRO: CustomMap precisa de CUSTOM_MAP_PATH=<caminho absoluto do csv>"; exit 1
fi
# nome errado falharia so depois de abrir o FSDS (180 s esperando uma pista que nao vem).
# Mesma lista do MAPAS_VALIDOS do rodar_simulacao.sh
MAPAS_VALIDOS="TrainingMap CompetitionMapTestday1 CompetitionMapTestday2 CompetitionMapTestday3 CompetitionMap1 CompetitionMap2 CompetitionMap3 CustomMap"
for m in $MAPAS; do
  [[ " $MAPAS_VALIDOS " == *" $m "* ]] || { echo "ERRO: mapa '$m' invalido. Validos: $MAPAS_VALIDOS"; exit 1; }
done
[ -x "$FSDS_DIR/FSDS.sh" ] || { echo "ERRO: $FSDS_DIR/FSDS.sh nao encontrado (rode o instalar.sh do mapping_engine)"; exit 1; }

# um lote inteiro com codigo_alterado=true nao serve de baseline: checa ANTES
if [ $PERMITIR_ALTERADO = 0 ] && [ -n "$(git -C "$M" status --porcelain 2>/dev/null)" ]; then
  echo "ERRO: arvore do git com mudanca nao commitada (o run gravaria codigo_alterado=true):"
  git -C "$M" status --short
  echo "Commite (ou use --permitir-alterado para um teste)."
  exit 1
fi

LOTE="$M/runs/lote_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOTE"
printf "mapa\trun\tvoltas\tstatus\tduracao_s\n" > "$LOTE/resumo.tsv"
RUN_ARGS=(--no-viewer)
[ $BAG = 0 ] && RUN_ARGS+=(--no-bag)
[ -n "$PARAMS" ] && RUN_ARGS+=(--params "$PARAMS")
echo "=== lote: $LOTE"
echo "=== mapas: $MAPAS | voltas: $VOLTAS | args do run: ${RUN_ARGS[*]}"
echo "=== commit: $(git -C "$M" rev-parse --short HEAD 2>/dev/null)"

RUN_PID=""; RUN_DIRS=()

fechar_fsds() {
  pgrep -f "$FSDS_BIN_PAT" >/dev/null || return 0
  pkill -TERM -f "$FSDS_BIN_PAT"
  for _ in $(seq 1 20); do pgrep -f "$FSDS_BIN_PAT" >/dev/null || return 0; sleep 0.5; done
  pkill -KILL -f "$FSDS_BIN_PAT"; sleep 1
}

caminho_mapa() {   # nome do menu -> caminho do asset no FSDS (UE4Project/Content/...)
  case "$1" in
    TrainingMap) echo "/Game/TrainingMap";;
    CustomMap) echo "/Game/customMap";;              # minusculo no projeto
    CompetitionMap*) echo "/Game/Competition/$1";;   # inclui os Testday
    *) echo "/Game/$1";;
  esac
}

abrir_fsds() {   # $1 = mapa. Mesmo preparo do abrir_fsds.sh, mas com o mapa na linha
  local mapa="$1" extra=()   # de comando: a URL do mapa tem de vir logo apos o binario
  [ "$mapa" = CustomMap ] && extra=(-CustomMapPath="$CUSTOM_MAP_PATH")
  cp "$ENGINE/config/settings.json" "$FSDS_DIR/settings.json"
  ( cd "$FSDS_DIR" && setsid ./FSDS.sh "$(caminho_mapa "$mapa")?listen" -windowed "${extra[@]}" \
      > "$LOTE/fsds_$mapa.log" 2>&1 & )
}

esperar_pista() {   # ate o RPC responder E o referee ter cones (no menu nao ha pista)
  local fim=$(( $(date +%s) + ESPERA_PISTA_S )) n
  while [ "$(date +%s)" -lt $fim ]; do
    n=$(timeout 10 python3 - "$ENGINE/fsds_python" 2>/dev/null <<'PYEOF'
import sys; sys.path.insert(0, sys.argv[1])
import fsds
c = fsds.FSDSClient(); c.confirmConnection()
print(len(c.getRefereeState().cones))
PYEOF
)
    n=$(echo "$n" | tail -n1)
    if [[ "$n" =~ ^[0-9]+$ ]] && [ "$n" -gt 0 ]; then echo "$n"; return 0; fi
    sleep 3
  done
  return 1
}

parar_run() {   # SIGTERM so no rodar_simulacao.sh: o trap dele (EXIT INT TERM) faz o
  # cleanup completo. TERM e nao INT: processo em segundo plano de um script nasce
  # IGNORANDO o SIGINT, e o bash nao deixa armar trap num sinal ignorado na entrada
  [ -n "$RUN_PID" ] || return
  if kill -0 "$RUN_PID" 2>/dev/null; then
    kill -TERM "$RUN_PID"
    # 90 s: um TERM durante a espera da INS (ate 60 s em primeiro plano) so e
    # atendido quando ela termina, e o cleanup ainda leva uns 20 s
    for _ in $(seq 1 180); do kill -0 "$RUN_PID" 2>/dev/null || break; sleep 0.5; done
    if kill -0 "$RUN_PID" 2>/dev/null; then
      echo "(run nao encerrou em 90 s, forcando)"
      kill -KILL -- -"$RUN_PID" 2>/dev/null
      # o ros2 launch (e todos os nos, o rosbag inclusive) fica num grupo proprio
      # (set -m no rodar_simulacao.sh), fora do grupo acima: o PID dele esta no run
      local lp; lp=$(cat "$RUN_DIR/LAUNCH_PID" 2>/dev/null)
      [[ "$lp" =~ ^[0-9]+$ ]] && kill -KILL -- -"$lp" 2>/dev/null
      # reserva: sem isto um rosbag sobrando ficaria gravando ate o fim do lote
      [ -n "$RUN_DIR" ] && pkill -INT -f "ros2 bag record -o $RUN_DIR/bag" 2>/dev/null
    fi
  fi
  RUN_PID=""
}

MAPA_ATUAL=""   # mapa em andamento, ainda sem linha no resumo.tsv
linha_resumo() {   # $1 run, $2 voltas, $3 status
  printf "%s\t%s\t%s\t%s\t%s\n" "$MAPA_ATUAL" "$1" "$2" "$3" $(( $(date +%s) - T0 )) >> "$LOTE/resumo.tsv"
  MAPA_ATUAL=""
}

voltas_do_run() { local n; n=$(grep -c '"lap_summary"' "$1/fsdsBridge.jsonl" 2>/dev/null); echo "${n:-0}"; }

montar_tabela() {
  [ ${#RUN_DIRS[@]} -gt 0 ] || { echo "(nenhum run para a tabela)"; return; }
  echo "=== tabela_voltas -> $LOTE/voltas.csv"
  python3 "$SCRIPT_DIR/analysis/tabela_voltas.py" "${RUN_DIRS[@]}" --saida "$LOTE/voltas.csv"
}

interrompido() {
  trap - INT TERM
  echo ""; echo "=== interrompido: encerrando o run atual e o FSDS ==="
  parar_run
  if [ -n "$MAPA_ATUAL" ]; then   # o mapa interrompido tambem entra no resumo
    if [ -n "$RUN_DIR" ]; then linha_resumo "$(basename "$RUN_DIR")" "$(voltas_do_run "$RUN_DIR")" interrompido
    else linha_resumo - 0 interrompido; fi
  fi
  fechar_fsds; montar_tabela
  echo "Resumo: $LOTE/resumo.tsv"; exit 130
}
trap interrompido INT TERM

if pgrep -f "$FSDS_BIN_PAT" >/dev/null; then
  echo "(havia um FSDS aberto; fechando para abrir no mapa certo)"
fi

for MAPA in $MAPAS; do
  echo ""; echo "################ $MAPA ################"
  T0=$(date +%s); MAPA_ATUAL="$MAPA"; RUN_DIR=""
  fechar_fsds
  abrir_fsds "$MAPA"
  echo "esperando a pista carregar..."
  if ! N_CONES=$(esperar_pista); then
    echo "ERRO: o FSDS nao abriu a pista $MAPA em $ESPERA_PISTA_S s (ver $LOTE/fsds_$MAPA.log); pulando"
    linha_resumo - 0 fsds_nao_abriu
    continue
  fi
  echo "pista carregada ($N_CONES cones no referee)"

  ANTES=$(cat "$M/runs/CURRENT" 2>/dev/null)
  # setsid: grupo de processos proprio, para o Ctrl+C deste terminal nao cair
  # direto nos nos (o README pede para evitar isso); quem encerra e o parar_run
  setsid "$SCRIPT_DIR/rodar_simulacao.sh" "${RUN_ARGS[@]}" --mapa "$MAPA" \
      > "$LOTE/$MAPA.log" 2>&1 < /dev/null &
  RUN_PID=$!

  RUN_DIR=""
  for _ in $(seq 1 60); do
    ATUAL=$(cat "$M/runs/CURRENT" 2>/dev/null)
    [ -n "$ATUAL" ] && [ "$ATUAL" != "$ANTES" ] && { RUN_DIR="$ATUAL"; break; }
    kill -0 "$RUN_PID" 2>/dev/null || break
    sleep 0.5
  done
  if [ -z "$RUN_DIR" ]; then
    echo "ERRO: o rodar_simulacao.sh nao criou o run (ver $LOTE/$MAPA.log); pulando"
    parar_run
    linha_resumo - 0 run_nao_subiu
    continue
  fi
  RUN_DIRS+=("$RUN_DIR")
  echo "run: $RUN_DIR"

  STATUS="ok"; FEITAS=0; ULTIMA=$(date +%s); LIMITE=$(( TIMEOUT_VOLTA + EXTRA_1A_VOLTA ))
  while [ "$FEITAS" -lt "$VOLTAS" ]; do
    sleep 2
    if ! kill -0 "$RUN_PID" 2>/dev/null; then STATUS="run_morreu"; break; fi
    N=$(voltas_do_run "$RUN_DIR")
    if [ "$N" -gt "$FEITAS" ]; then
      FEITAS=$N; ULTIMA=$(date +%s); LIMITE=$TIMEOUT_VOLTA
      echo "  $MAPA: volta $FEITAS/$VOLTAS ($(date +%H:%M:%S))"
    elif [ $(( $(date +%s) - ULTIMA )) -gt "$LIMITE" ]; then
      STATUS="timeout"; echo "  $MAPA: ${LIMITE} s sem volta nova; desistindo deste mapa"; break
    fi
  done
  parar_run
  FEITAS=$(voltas_do_run "$RUN_DIR")
  linha_resumo "$(basename "$RUN_DIR")" "$FEITAS" "$STATUS"
  echo "$MAPA: $FEITAS voltas, $STATUS"
done

trap - INT TERM
fechar_fsds
montar_tabela
echo ""; column -t -s $'\t' "$LOTE/resumo.tsv"
echo "Lote em $LOTE"
