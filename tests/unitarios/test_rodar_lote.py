"""test_rodar_lote.py -- testa o tests/rodar_lote.sh sem FSDS e sem ROS.

O rodar_lote.sh e copiado para um repositorio falso em tmp_path, ao lado de um
rodar_simulacao.sh FALSO (cria o run, grava lap_summary no fsdsBridge.jsonl e,
ao receber SIGTERM, marca o cleanup). O FSDS tambem e falso: um FSDS.sh que abre
um processo "Blocks" parado, e uma biblioteca fsds com um referee de mentira.
O FSDS_BIN_PAT aponta para o caminho do Blocks falso, entao o pkill do lote
nunca atinge um FSDS de verdade aberto na maquina.

Rodar (da raiz do repositorio):
    python3 -m pytest tests/unitarios/test_rodar_lote.py -v
"""
import os
import shutil
import signal
import subprocess
from pathlib import Path

import pytest

LOTE_SH = Path(__file__).resolve().parents[1] / "rodar_lote.sh"

FAKE_SIM = r"""#!/bin/bash
# rodar_simulacao.sh falso. FAKE_LAPS = quantas voltas grava (uma a cada FAKE_DT s);
# FAKE_MODE=morrer sai sozinho depois das voltas; FAKE_MODE=sem_run sai sem criar run.
M="$(dirname "$(cd "$(dirname "$0")" && pwd)")"
[ "$FAKE_MODE" = sem_run ] && exit 1
RUN="$M/runs/$(date +%Y%m%d_%H%M%S_%N)"
mkdir -p "$RUN"
echo "$@" > "$RUN/args"
trap 'echo TERM > "$RUN/cleanup"; kill $! 2>/dev/null; exit 0' TERM
echo "$RUN" > "$M/runs/CURRENT"
for i in $(seq 1 "${FAKE_LAPS:-100}"); do
  sleep "${FAKE_DT:-0.3}"
  echo "{\"ev\": \"lap_summary\", \"lap\": $i}" >> "$RUN/fsdsBridge.jsonl"
done
[ "$FAKE_MODE" = morrer ] && exit 1
sleep 1000 & wait
"""

FAKE_TABELA = """import sys, pathlib
saida = sys.argv[sys.argv.index("--saida") + 1]
pathlib.Path(saida).write_text("\\n".join(a for a in sys.argv[1:] if not a.startswith("--") and a != saida))
"""

FAKE_FSDS_LIB = """import os
class _Ref:
    def __init__(self):
        self.cones = [] if os.environ.get("FAKE_PISTA") == "0" else [1, 2, 3]
class FSDSClient:
    def confirmConnection(self):
        pass
    def getRefereeState(self):
        return _Ref()
"""


def _exec(path: Path, texto: str):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(texto)
    path.chmod(0o755)


@pytest.fixture
def ambiente(tmp_path):
    repo = tmp_path / "repo"
    engine = tmp_path / "engine"
    _exec(repo / "tests" / "rodar_lote.sh", LOTE_SH.read_text())
    _exec(repo / "tests" / "rodar_simulacao.sh", FAKE_SIM)
    _exec(repo / "tests" / "analysis" / "tabela_voltas.py", FAKE_TABELA)
    (repo / "runs").mkdir()
    blocks = engine / "fsds-v2.2.0-linux" / "FSOnline" / "Binaries" / "Linux" / "Blocks"
    # sem exec: o bash precisa continuar com o caminho do Blocks na linha de comando
    _exec(blocks, "#!/bin/bash\ntrap 'kill $! 2>/dev/null; exit 0' TERM\nsleep 1000 & wait\n")
    _exec(engine / "fsds-v2.2.0-linux" / "FSDS.sh",
          '#!/bin/bash\necho "$1" >> "$(dirname "$0")/urls"\necho "$@" >> "$(dirname "$0")/args"\n'
          'exec "$(dirname "$0")/FSOnline/Binaries/Linux/Blocks" "$@"\n')
    _exec(engine / "fsds_python" / "fsds.py", FAKE_FSDS_LIB)
    _exec(engine / "config" / "settings.json", "{}")
    env = dict(os.environ,
               MAPPING_ENGINE_DIR=str(engine),
               FSDS_BIN_PAT=str(blocks),
               EXTRA_1A_VOLTA="0",
               ESPERA_PISTA_S="5")
    yield repo, env, str(blocks)
    subprocess.run(["pkill", "-KILL", "-f", str(blocks)])
    subprocess.run(["pkill", "-KILL", "-f", str(repo)])


def rodar(repo, env, *args, timeout=60, **extra_env):
    return subprocess.run([str(repo / "tests" / "rodar_lote.sh"), *args],
                          env=dict(env, **extra_env), capture_output=True, text=True,
                          timeout=timeout)


def resumo(repo):
    lote = sorted((repo / "runs").glob("lote_*"))[-1]
    linhas = (lote / "resumo.tsv").read_text().splitlines()[1:]
    return lote, [linha.split("\t") for linha in linhas]


def runs_criados(repo):
    return sorted(p for p in (repo / "runs").iterdir() if p.is_dir() and not p.name.startswith("lote_"))


def test_para_em_n_voltas_com_cleanup(ambiente):
    repo, env, blocks = ambiente
    # volta a cada 3 s (> a conferencia de 2 s do lote, como no FSDS): para na 2a exata
    r = rodar(repo, env, "--voltas", "2", "--mapas", "TrainingMap CompetitionMap1", FAKE_DT="3")
    assert r.returncode == 0, r.stdout + r.stderr
    lote, linhas = resumo(repo)
    assert [(l[0], l[2], l[3]) for l in linhas] == [("TrainingMap", "2", "ok"),
                                                    ("CompetitionMap1", "2", "ok")]
    runs = runs_criados(repo)
    assert len(runs) == 2
    for run, mapa in zip(runs, ["TrainingMap", "CompetitionMap1"]):
        assert (run / "cleanup").read_text().strip() == "TERM"   # cleanup do run rodou
        args = (run / "args").read_text().split()
        # a localizacao pura e o padrao do rodar_simulacao.sh: nao vai flag
        assert args == ["--no-viewer", "--mapa", mapa]
    # a tabela recebeu os dois runs, e nenhum FSDS falso ficou aberto
    assert sorted((lote / "voltas.csv").read_text().split()) == sorted(map(str, runs))
    assert subprocess.run(["pgrep", "-f", blocks]).returncode != 0
    # caminho do asset: os mapas de competicao ficam em Content/Competition/
    urls = (Path(blocks).parents[3] / "urls").read_text().split()
    assert urls == ["/Game/TrainingMap?listen", "/Game/Competition/CompetitionMap1?listen"]


def test_timeout_sem_volta_nova_segue_para_o_proximo(ambiente):
    repo, env, _ = ambiente
    r = rodar(repo, env, "--voltas", "5", "--timeout-volta", "3",
              "--mapas", "TrainingMap CompetitionMap2", FAKE_LAPS="1")
    assert r.returncode == 0, r.stdout + r.stderr
    _, linhas = resumo(repo)
    assert [(l[0], l[2], l[3]) for l in linhas] == [("TrainingMap", "1", "timeout"),
                                                    ("CompetitionMap2", "1", "timeout")]
    assert all((run / "cleanup").exists() for run in runs_criados(repo))


def test_run_que_morre_e_registrado(ambiente):
    repo, env, _ = ambiente
    rodar(repo, env, "--voltas", "5", "--mapas", "TrainingMap", FAKE_LAPS="1", FAKE_MODE="morrer")
    _, linhas = resumo(repo)
    assert (linhas[0][2], linhas[0][3]) == ("1", "run_morreu")


def test_run_que_nao_sobe_e_registrado(ambiente):
    repo, env, _ = ambiente
    rodar(repo, env, "--mapas", "TrainingMap", FAKE_MODE="sem_run")
    _, linhas = resumo(repo)
    assert (linhas[0][1], linhas[0][3]) == ("-", "run_nao_subiu")


def test_pista_que_nao_carrega_e_pulada(ambiente):
    repo, env, _ = ambiente
    rodar(repo, env, "--mapas", "TrainingMap", FAKE_PISTA="0")
    _, linhas = resumo(repo)
    assert linhas[0][3] == "fsds_nao_abriu"
    assert runs_criados(repo) == []


def test_recusa_arvore_suja(ambiente):
    repo, env, _ = ambiente
    if shutil.which("git") is None:
        pytest.skip("sem git")
    subprocess.run(["git", "init", "-q", str(repo)], check=True)
    r = rodar(repo, env, "--mapas", "TrainingMap")
    assert r.returncode == 1 and "nao commitada" in r.stdout
    assert not list((repo / "runs").glob("lote_*"))


@pytest.mark.parametrize("args", [["--voltas", "0"], ["--voltas", "x"], ["--mapas", "CustomMap"],
                                  ["--opcao-que-nao-existe"], ["--mapas", "TrainingMap Trainingmap"],
                                  ["--params", "/nao/existe.yaml"],
                                  ["--sem-localizacao"]])   # saiu na Fase 6: localizacao e o padrao
def test_argumentos_invalidos(ambiente, args):
    repo, env, _ = ambiente
    r = rodar(repo, env, *args)
    assert r.returncode == 1 and "ERRO" in r.stdout
    assert not list((repo / "runs").glob("lote_*"))


def test_ctrl_c_grava_o_mapa_interrompido(ambiente):
    repo, env, blocks = ambiente
    proc = subprocess.Popen([str(repo / "tests" / "rodar_lote.sh"), "--voltas", "5",
                             "--mapas", "TrainingMap CompetitionMap1"],
                            env=dict(env, FAKE_DT="1"), stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True,
                            # SIGINT padrao: se o pytest herdou o SIGINT ignorado (rodando
                            # em segundo plano), o bash nao deixaria o lote armar o trap
                            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
    try:
        saida = ""
        for linha in proc.stdout:   # espera a 1a volta do 1o mapa
            saida += linha
            if "TrainingMap: volta" in linha:
                break
        proc.send_signal(signal.SIGINT)
        saida += proc.communicate(timeout=60)[0]
    finally:
        proc.kill()
    assert proc.returncode == 130, saida
    lote, linhas = resumo(repo)
    assert len(linhas) == 1 and linhas[0][0] == "TrainingMap" and linhas[0][3] == "interrompido"
    assert int(linhas[0][2]) >= 1
    (run,) = runs_criados(repo)
    assert (run / "cleanup").read_text().strip() == "TERM"
    assert (lote / "voltas.csv").read_text().split() == [str(run)]
    assert subprocess.run(["pgrep", "-f", blocks]).returncode != 0


def test_custom_map_path_relativo_vira_absoluto(ambiente, tmp_path, monkeypatch):
    repo, env, blocks = ambiente
    (tmp_path / "pista.csv").write_text("x\n")
    monkeypatch.chdir(tmp_path)
    r = rodar(repo, env, "--voltas", "1", "--mapas", "CustomMap", CUSTOM_MAP_PATH="pista.csv")
    assert r.returncode == 0, r.stdout + r.stderr
    args = (Path(blocks).parents[3] / "args").read_text().split()
    assert args[0] == "/Game/customMap?listen"
    assert f"-CustomMapPath={tmp_path / 'pista.csv'}" in args
