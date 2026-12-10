"""tabela_voltas.py -- monta UMA tabela (CSV) com UMA LINHA POR VOLTA a partir de
runs do FSDS e do sim2d (Etapa 4, passo 1.12).

Uso (da raiz do repositorio):
    python3 tests/analysis/tabela_voltas.py runs/20261209_160613 /tmp/sim2d_1c --saida voltas.csv
"""
import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

# Ordem das colunas no CSV; as planner_* entram entre "aggr" e "cones_volta".
COLUNAS_INICIO = ["run_id", "origem", "mapa", "commit", "codigo_alterado", "localizacao",
                  "slam", "noise_level", "n_cones_gt", "volta", "modo", "aggr"]
COLUNAS_FIM = ["cones_volta", "tempo_volta", "ambiguo", "saiu_pista", "dnf", "obs_folga_min"]

# Folga (s) ao comparar tempos do referee (fsdsBridge, lido a ~1 Hz) com os do carNode:
# o carro fecha a volta, reconstroi a trajetoria e troca de modo alguns decimos antes ou
# depois do referee. Bem menor que qualquer volta (>= ~30 s).
FOLGA_S = 2.0


def ler_argumentos() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Gera uma tabela com uma linha por volta a partir de runs do FSDS e do sim2d."
    )
    parser.add_argument(
        "pastas",
        nargs="+",                       # "+" = uma ou mais; sem nenhuma, da erro
        help="pastas de run (com carNode.jsonl) ou pastas que contem runs",
    )
    parser.add_argument(
        "--saida",
        default="voltas.csv",            # usado quando a opcao nao e passada
        help="arquivo CSV de saida (padrao: voltas.csv)",
    )
    return parser.parse_args()


def achar_runs(caminhos: list[str]) -> list[Path]:
    """Recebe a lista de caminhos digitados (args.pastas) e devolve a lista das
    pastas de run. Um caminho pode ser o proprio run ou uma pasta com runs dentro
    (um nivel)."""
    runs = []
    for texto in caminhos:
        caminho = Path(texto)
        if not caminho.is_dir():
            print(f"aviso: {caminho} nao existe ou nao e uma pasta; ignorado")
            continue
        if (caminho / "carNode.jsonl").exists():          # o proprio caminho e um run
            runs.append(caminho)
            continue
        achados = [sub for sub in sorted(caminho.iterdir())
                   if sub.is_dir() and (sub / "carNode.jsonl").exists()]
        if not achados:
            print(f"aviso: nenhum run encontrado em {caminho}")
        runs.extend(achados)
    return runs


def ler_eventos(arquivo: Path) -> pd.DataFrame:
    """Le um .jsonl (um JSON por linha) e devolve uma tabela com uma linha por evento.
    Arquivo ausente -> tabela vazia. Linha cortada (run interrompido) -> pulada."""
    if not arquivo.exists():
        return pd.DataFrame()
    eventos = []
    with open(arquivo, "r", encoding="utf-8") as f:
        for linha in f:
            if not linha.strip():                 # linha vazia
                continue
            try:
                eventos.append(json.loads(linha))
            except json.JSONDecodeError:
                continue
    return pd.DataFrame(eventos)


def filtrar(eventos: pd.DataFrame, nome: str) -> pd.DataFrame:
    """Linhas de um tipo de evento. Tabela vazia (ou sem a coluna 'ev') -> tabela vazia."""
    if eventos.empty or "ev" not in eventos.columns:
        return pd.DataFrame()
    return eventos[eventos["ev"] == nome]


def origem_do_run(pasta: Path) -> str:
    """'sim2d' se a pasta tem sim2d.jsonl; senao 'fsds'."""
    return "sim2d" if (pasta / "sim2d.jsonl").exists() else "fsds"


def info_run(pasta: Path, origem: str, carro: pd.DataFrame, eventos_sim: pd.DataFrame) -> dict:
    """O que e igual em todas as voltas do run."""
    info = {"run_id": pasta.name, "origem": origem}

    starts = filtrar(carro, "run_start")
    start = starts.iloc[0] if not starts.empty else pd.Series(dtype=object)
    info["commit"] = start.get("commit")
    info["codigo_alterado"] = start.get("codigo_alterado")
    info["mapa"] = start.get("mapa")

    planner = start.get("planner")
    if isinstance(planner, dict):
        for nome, valor in planner.items():
            info["planner_" + nome] = valor

    gt = filtrar(eventos_sim, "gt_track")
    cones = gt.iloc[0].get("cones") if not gt.empty else None
    info["n_cones_gt"] = len(cones) if isinstance(cones, list) else None

    if origem == "fsds":
        info["slam"] = "cartographer"
        info["noise_level"] = None
    else:
        info["slam"] = start.get("slam")
        info["noise_level"] = start.get("noise_level")
    return info


def tempo_troca_v2(pasta: Path) -> float | None:
    """t (parede) em que a localizacao pura comecou (start_ok do troca_v2), ou None."""
    eventos = filtrar(ler_eventos(pasta / "eventos_v2.jsonl"), "start_ok")
    if eventos.empty or "t_wall" not in eventos.columns:
        return None
    return float(eventos["t_wall"].min())


def acrescentar_localizacao(voltas: pd.DataFrame, origem: str, pasta: Path) -> pd.DataFrame:
    """localizacao POR VOLTA (so FSDS): True se a volta foi feita na maior parte em
    localizacao pura, isto e, a troca (start_ok) saiu ate a METADE da volta. O troca_v2
    espera o carro fechar a volta N e depois procura uma reta, entao a troca pode sair
    varios segundos dentro da volta N+1. Troca feita mas sem start_ok no log -> vazio
    (nao da para saber em que volta)."""
    if origem != "fsds":
        return voltas.assign(localizacao=None)
    if not (pasta / "V2_SWITCH_DONE").exists():
        return voltas.assign(localizacao=False)
    t_troca = tempo_troca_v2(pasta)
    if t_troca is None:
        print(f"aviso: {pasta} tem V2_SWITCH_DONE mas nenhum start_ok em eventos_v2.jsonl")
        return voltas.assign(localizacao=None)
    meio = voltas["t"] - voltas["tempo_volta"] / 2
    return voltas.assign(localizacao=(t_troca <= meio))


def voltas_do_run(origem: str, carro: pd.DataFrame, eventos_sim: pd.DataFrame) -> pd.DataFrame | None:
    """Uma linha por volta (do lap_summary), ordenada por t (fim da volta).
    No FSDS o lap_summary esta no fsdsBridge.jsonl; no sim2d, no carNode.jsonl."""
    fonte = eventos_sim if origem == "fsds" else carro
    resumo = filtrar(fonte, "lap_summary")
    if resumo.empty:
        return None
    if "ambiguo" not in resumo.columns:
        resumo = resumo.assign(ambiguo=False)
    voltas = resumo[["t", "lap", "lap_time", "doo_lap", "ambiguo"]].rename(
        columns={"lap": "volta", "lap_time": "tempo_volta", "doo_lap": "cones_volta"})
    voltas["ambiguo"] = voltas["ambiguo"].fillna(False).astype(bool)
    return voltas.sort_values("t").reset_index(drop=True)


def acrescentar_trajetoria(voltas: pd.DataFrame, carro: pd.DataFrame) -> pd.DataFrame:
    """aggr e folga da trajetoria em uso no FIM de cada volta: ultimo traj_build ate
    FOLGA_S antes do fim pelo referee (o build da volta seguinte sai quando o CARRO fecha
    a volta, que pode ser um pouco antes do referee). Voltas de EXPLORE nao usam
    trajetoria: aggr e folga vazios. Precisa da coluna modo (acrescentar_modo antes)."""
    if "modo" not in voltas.columns:
        raise ValueError("acrescentar_trajetoria precisa da coluna modo (rode acrescentar_modo antes)")
    builds = filtrar(carro, "traj_build")
    if builds.empty:
        return voltas.assign(aggr=np.nan, obs_folga_min=np.nan)
    builds = (builds.reindex(columns=["t", "aggr", "folga_min_m"])
              .rename(columns={"folga_min_m": "obs_folga_min"})
              .astype({"t": float})                  # merge_asof exige o mesmo tipo
              .sort_values("t"))
    voltas = voltas.astype({"t": float})
    voltas["t_busca"] = voltas["t"] - FOLGA_S
    voltas = pd.merge_asof(voltas, builds.rename(columns={"t": "t_busca"}),
                           on="t_busca", direction="backward").drop(columns=["t_busca"])
    voltas.loc[voltas["modo"] == "EXPLORE", ["aggr", "obs_folga_min"]] = np.nan
    return voltas


def acrescentar_modo(voltas: pd.DataFrame, carro: pd.DataFrame) -> pd.DataFrame:
    """EXPLORE nas voltas ate a da primeira troca para TRACK; TRACK nas seguintes.

    O mode_switch traz lap = voltas que o carro ja tinha fechado quando trocou. Nao se
    compara o t da troca com o fim da volta pelo referee: a troca pode sair um pouco
    antes ou um pouco depois da linha. Tres casos (explore = volta <= max(lap, 1)):
      - lap=0 (build pre_lap1, ANTES de cruzar a linha): so a volta 1 e EXPLORE.
      - lap=1 (pre_lap1 nao disparou; build lap1, logo DEPOIS da linha): so a volta 1
        e EXPLORE; a volta 2 ja e toda em TRACK (runs 20261210_010135 e 000019).
      - lap>=2 (o build falhou e um retry deu certo depois): voltas 1..lap sao EXPLORE.
    Limitacao: um retry que de certo no MEIO da volta N (lap=N-1) marca a volta N como
    TRACK, embora o comeco dela tenha sido em EXPLORE. Inclui lap=1 vindo de um retry
    (reason=retry no traj_build) no meio da volta 2, e nao do build lap1.
    Log sem o campo lap: volta que acabou ate FOLGA_S depois da troca."""
    trocas = filtrar(carro, "mode_switch")
    if not trocas.empty and "to" in trocas.columns:
        trocas = trocas[trocas["to"] == "TRACK"]
    if trocas.empty:
        return voltas.assign(modo="EXPLORE")
    troca = trocas.sort_values("t").iloc[0]
    lap = troca.get("lap")
    if lap is not None and pd.notna(lap):
        explore = voltas["volta"] <= max(int(lap), 1)
    else:
        explore = voltas["t"] < troca["t"] + FOLGA_S
    return voltas.assign(modo=np.where(explore, "EXPLORE", "TRACK"))


def acrescentar_sim2d(voltas: pd.DataFrame, origem: str, eventos_sim: pd.DataFrame) -> pd.DataFrame:
    """saiu_pista (saidas por volta) e dnf (corrida nao terminou). No FSDS: vazios."""
    if origem == "fsds":
        return voltas.assign(saiu_pista=np.nan, dnf=None)
    saidas = filtrar(eventos_sim, "off_track")
    if saidas.empty:
        voltas["saiu_pista"] = 0
    else:
        contagem = saidas.groupby("lap").size()
        voltas["saiu_pista"] = voltas["volta"].map(contagem).fillna(0).astype(int)
    fim = filtrar(eventos_sim, "run_end")
    voltas["dnf"] = (fim.iloc[0].get("result") != "completed") if not fim.empty else True
    return voltas


def linha_parcial(origem: str, eventos_sim: pd.DataFrame) -> pd.DataFrame | None:
    """So FSDS: cones derrubados depois da ultima volta completa, numa linha 'parcial'."""
    if origem != "fsds":
        return None
    fim = filtrar(eventos_sim, "run_end")
    if fim.empty:
        return None
    resto = fim.iloc[0].get("doo_apos_ultima_volta")
    if resto is None or pd.isna(resto) or resto <= 0:
        return None
    return pd.DataFrame([{"modo": "parcial", "cones_volta": resto}])


def processar_run(pasta: Path) -> pd.DataFrame | None:
    """Tabela completa de um run (sem a coluna t), ou None se o run nao tem voltas."""
    origem = origem_do_run(pasta)
    carro = ler_eventos(pasta / "carNode.jsonl")
    eventos_sim = ler_eventos(pasta / ("sim2d.jsonl" if origem == "sim2d" else "fsdsBridge.jsonl"))

    info = info_run(pasta, origem, carro, eventos_sim)
    voltas = voltas_do_run(origem, carro, eventos_sim)
    if voltas is None:
        print(f"aviso: {pasta} sem lap_summary (run antigo?); pulado")
        return None

    voltas = acrescentar_modo(voltas, carro)
    voltas = acrescentar_trajetoria(voltas, carro)
    voltas = acrescentar_localizacao(voltas, origem, pasta)
    voltas = acrescentar_sim2d(voltas, origem, eventos_sim)

    parcial = linha_parcial(origem, eventos_sim)
    if parcial is not None:
        voltas = pd.concat([voltas, parcial], ignore_index=True)

    return voltas.assign(**info).drop(columns=["t"])


def salvar(tabelas: list[pd.DataFrame], saida: str) -> None:
    """Junta as tabelas dos runs, ordena as colunas e escreve o CSV."""
    if not tabelas:
        print("aviso: nenhum run com voltas; nada salvo")
        return
    tabela = pd.concat(tabelas, ignore_index=True)
    planner = [c for c in tabela.columns if c.startswith("planner_")]
    tabela = tabela.reindex(columns=COLUNAS_INICIO + planner + COLUNAS_FIM)
    tabela["volta"] = tabela["volta"].astype("Int64")     # inteiro que aceita vazio
    tabela.to_csv(saida, index=False)
    print(f"{len(tabela)} linhas em {saida}")


def main() -> None:
    args = ler_argumentos()
    tabelas = []
    for pasta in achar_runs(args.pastas):
        tabela = processar_run(pasta)
        if tabela is not None:
            tabelas.append(tabela)
    salvar(tabelas, args.saida)


if __name__ == "__main__":
    main()