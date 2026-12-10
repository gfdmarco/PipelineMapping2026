"""Testes do tests/analysis/tabela_voltas.py (Etapa 4, passo 1.14), sem FSDS e sem ROS.

Cada teste monta runs FALSOS numa pasta temporaria (tmp_path, do pytest), com poucos
eventos escritos a mao, e confere as linhas da tabela.

Uso: python3 -m pytest tests/unitarios/test_tabela_voltas.py -q
"""
import importlib.util
import json
from pathlib import Path

import pandas as pd

# tests/analysis nao e um pacote: carrega o script pelo caminho.
_ARQ = Path(__file__).resolve().parents[1] / "analysis" / "tabela_voltas.py"
_spec = importlib.util.spec_from_file_location("tabela_voltas", _ARQ)
tv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tv)

PLANNER = {"safety_margin": 0.9, "max_lat_acc": 6.0}


def escrever(arquivo: Path, eventos: list[dict], linha_cortada: bool = False) -> None:
    """Escreve um .jsonl (um evento por linha); opcionalmente uma ultima linha cortada."""
    arquivo.parent.mkdir(parents=True, exist_ok=True)
    with open(arquivo, "w", encoding="utf-8") as f:
        for ev in eventos:
            f.write(json.dumps(ev) + "\n")
        if linha_cortada:
            f.write('{"t": 999, "ev": "lap_su')


def run_fsds(pasta: Path, doo_apos: int = 0, com_mode_switch: bool = True,
             localizacao: bool = True) -> Path:
    """Run do FSDS com 3 voltas; troca para TRACK entre o fim da volta 1 e o da 2."""
    carro = [
        {"t": 100, "ev": "run_start", "commit": "abc1234", "codigo_alterado": False,
         "mapa": "TrainingMap", "planner": PLANNER},
        {"t": 180, "ev": "traj_build", "aggr": 0.0, "folga_min_m": 1.43},
        {"t": 270, "ev": "traj_build", "aggr": 0.25, "folga_min_m": 1.53},
    ]
    if com_mode_switch:
        carro.append({"t": 190, "ev": "mode_switch", "frm": "EXPLORE", "to": "TRACK"})
    escrever(pasta / "carNode.jsonl", carro, linha_cortada=True)
    escrever(pasta / "fsdsBridge.jsonl", [
        {"t": 101, "ev": "gt_track", "cones": [[0, 0, 1, 0]] * 196},
        {"t": 184, "ev": "lap_summary", "lap": 1, "lap_time": 84.4, "doo_lap": 0, "doo_total": 0},
        {"t": 268, "ev": "lap_summary", "lap": 2, "lap_time": 84.0, "doo_lap": 1, "doo_total": 1},
        {"t": 329, "ev": "lap_summary", "lap": 3, "lap_time": 61.0, "doo_lap": 6, "doo_total": 7},
        {"t": 340, "ev": "run_end", "doo": 7 + doo_apos, "doo_apos_ultima_volta": doo_apos},
    ])
    if localizacao:
        (pasta / "V2_SWITCH_DONE").touch()
    return pasta


def run_sim2d(pasta: Path, result: str = "completed") -> Path:
    """Corrida do sim2d com 2 voltas, 1 cone na volta 2 e 2 saidas de pista na volta 2."""
    escrever(pasta / "carNode.jsonl", [
        {"t": 0, "ev": "run_start", "commit": "abc1234", "mapa": "sim2d_42",
         "slam": "ideal", "noise_level": 0.3, "planner": PLANNER},
        {"t": 50, "ev": "lap_summary", "lap": 1, "lap_time": 50.0, "doo_lap": 0, "fonte": "sim2d"},
        {"t": 100, "ev": "lap_summary", "lap": 2, "lap_time": 50.0, "doo_lap": 1, "fonte": "sim2d"},
    ])
    escrever(pasta / "sim2d.jsonl", [
        {"t": 0, "ev": "gt_track", "cones": [[0, 0, 1, 0]] * 10},
        {"t": 70, "ev": "cone_hit", "cone": 3, "cls": 1, "lap": 2},
        {"t": 70, "ev": "off_track", "lap": 2},
        {"t": 71, "ev": "off_track", "lap": 2},
        {"t": 100, "ev": "run_end", "result": result},
    ])
    return pasta


# ---------------------------------------------------------------- achar_runs

def test_achar_runs_aceita_run_e_pasta_mae(tmp_path):
    fsds = run_fsds(tmp_path / "fsds")
    mae = tmp_path / "sim"
    run_sim2d(mae / "t000")
    run_sim2d(mae / "t001")
    (mae / "nao_e_run").mkdir()                       # pasta sem carNode.jsonl: ignorada
    runs = tv.achar_runs([str(fsds), str(mae), str(tmp_path / "nao_existe")])
    assert runs == [fsds, mae / "t000", mae / "t001"]


# ---------------------------------------------------------------- ler_eventos

def test_ler_eventos_pula_linha_cortada_e_arquivo_ausente(tmp_path):
    pasta = run_fsds(tmp_path / "fsds")
    eventos = tv.ler_eventos(pasta / "carNode.jsonl")
    assert len(eventos) == 4                          # a 5a linha (cortada) foi pulada
    assert tv.ler_eventos(pasta / "nao_existe.jsonl").empty


# ---------------------------------------------------------------- run do FSDS

def test_fsds_linhas_por_volta(tmp_path):
    tab = tv.processar_run(run_fsds(tmp_path / "fsds"))
    assert len(tab) == 3
    assert list(tab["volta"]) == [1, 2, 3]
    assert list(tab["cones_volta"]) == [0, 1, 6]
    assert list(tab["tempo_volta"]) == [84.4, 84.0, 61.0]
    assert "t" not in tab.columns                     # t so serve por dentro


def test_fsds_modo_e_trajetoria_em_uso(tmp_path):
    tab = tv.processar_run(run_fsds(tmp_path / "fsds"))
    assert list(tab["modo"]) == ["EXPLORE", "TRACK", "TRACK"]
    # volta 2 termina em t=268, ANTES do build de t=270: ainda usa o de t=180
    assert list(tab["aggr"]) == [0.0, 0.0, 0.25]
    assert list(tab["obs_folga_min"]) == [1.43, 1.43, 1.53]


def test_fsds_informacoes_do_run(tmp_path):
    tab = tv.processar_run(run_fsds(tmp_path / "fsds"))
    linha = tab.iloc[0]
    assert linha["origem"] == "fsds"
    assert linha["mapa"] == "TrainingMap"
    assert linha["commit"] == "abc1234"
    assert linha["slam"] == "cartographer"
    assert bool(linha["localizacao"]) is True
    assert linha["n_cones_gt"] == 196
    assert linha["planner_safety_margin"] == 0.9
    assert pd.isna(linha["saiu_pista"])               # nao medido no FSDS: vazio, nao 0


def test_fsds_sem_localizacao(tmp_path):
    tab = tv.processar_run(run_fsds(tmp_path / "fsds", localizacao=False))
    assert bool(tab.iloc[0]["localizacao"]) is False


def test_fsds_linha_parcial(tmp_path):
    tab = tv.processar_run(run_fsds(tmp_path / "fsds", doo_apos=2))
    assert len(tab) == 4
    parcial = tab.iloc[-1]
    assert parcial["modo"] == "parcial"
    assert parcial["cones_volta"] == 2
    assert pd.isna(parcial["volta"])
    assert tab["cones_volta"].sum() == 9              # fecha com o doo do run_end


def test_fsds_sem_mode_switch_tudo_explore(tmp_path):
    tab = tv.processar_run(run_fsds(tmp_path / "fsds", com_mode_switch=False))
    assert set(tab["modo"]) == {"EXPLORE"}


# ---------------------------------------------------------------- corrida do sim2d

def test_sim2d_saidas_e_dnf(tmp_path):
    tab = tv.processar_run(run_sim2d(tmp_path / "t000"))
    assert tab.iloc[0]["origem"] == "sim2d"
    assert list(tab["cones_volta"]) == [0, 1]
    assert list(tab["saiu_pista"]) == [0, 2]
    assert list(tab["dnf"]) == [False, False]
    assert tab.iloc[0]["noise_level"] == 0.3
    assert tab.iloc[0]["n_cones_gt"] == 10
    assert pd.isna(tab.iloc[0]["localizacao"])        # so existe no FSDS


def test_sim2d_corrida_incompleta(tmp_path):
    tab = tv.processar_run(run_sim2d(tmp_path / "t000", result="off_track"))
    assert all(tab["dnf"])


# ---------------------------------------------------------------- casos de borda

def test_run_antigo_sem_lap_summary_e_pulado(tmp_path, capsys):
    pasta = tmp_path / "antigo"
    escrever(pasta / "carNode.jsonl", [{"t": 1, "ev": "run_start"}])
    assert tv.processar_run(pasta) is None
    assert "sem lap_summary" in capsys.readouterr().out


# ---------------------------------------------------------------- CSV final

def test_salvar_ordem_das_colunas_e_volta_inteira(tmp_path):
    tabelas = [tv.processar_run(run_fsds(tmp_path / "fsds", doo_apos=1)),
               tv.processar_run(run_sim2d(tmp_path / "t000"))]
    saida = tmp_path / "voltas.csv"
    tv.salvar(tabelas, str(saida))
    csv = pd.read_csv(saida)
    assert len(csv) == 6                              # 3 + parcial + 2
    colunas = list(csv.columns)
    assert colunas[:12] == tv.COLUNAS_INICIO
    assert colunas[-6:] == tv.COLUNAS_FIM
    assert colunas[12:-6] == ["planner_safety_margin", "planner_max_lat_acc"]
    assert saida.read_text().splitlines()[1].split(",")[9] == "1"   # "1", nao "1.0"