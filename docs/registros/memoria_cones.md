> **Nota (Etapa 6, migração de 08/12/2026):** este registro é anterior à migração e não foi reescrito. Os caminhos citados são os do `Mapping2026`. Correspondência com o `mapping_cartographer`:
>
> | Antes | Agora |
> |---|---|
> | `Tests/Tests/replay/replay.sh` | `tests/rodar_replay.sh` |
> | scripts `.py` de `Tests/Tests/replay/` e das subpastas `duplicados/`, `memoria_cones/`, `localizacao/`, `localizacao_v2/` | `tests/replay/` |
> | `test_*_offline.py`, `_harness.py` | `tests/unitarios/` |
> | `Tests/Tests/sim2d/sim2d.py`, `replay/memoria_cones/sim2d_memoria.py` | `tests/sim2d/` |
> | `~/Mapping2026/Pipeline/src/autonomous_vehicle` | `src/pipeline/autonomous_vehicle` |
> | `~/Mapping2026/runs/` | `runs/` |
> | `*.patch`, `*_novo.py`, `carNode_orig.py`, `fase_a.sh`, `fase_b.sh`, `lap3_cutover.py`, `dedup_relay.py`, `compare_fase_b.py`, `regressao_bag.py` | não migraram (continuam no `Mapping2026`) |

# Memória curta de cones na rota local (08/12)

No EXPLORE, o PathPlanner via só os cones do frame atual. A `LocalConeMemory` guarda as detecções até 12 m no frame odom, com a pose no carimbo da captura. A cada frame ela entrega ao planejador, na pose odom atual:
- os cones vistos no frame;
- os vistos nos últimos `local_memory_s` com 2 ou mais detecções;
- as detecções além de 12 m, projetadas para a pose atual.

Não mexe no mapa global, na detecção de volta nem no TRACK. O fallback local do TRACK também usa a memória.

Está no `main` do `autonomous_vehicle` desde o PR #2 (`9ce0170`). O CarNode usa `local_memory_s` = 5.0. Para desligar, use `local_memory_s:=0.0`: o Humble rejeita o inteiro `0`. No `Mission`, o padrão é 0, então o sim2d não muda.

O replay da memória exige `replay.sh --rate 1`. A janela usa o relógio de parede, e com `--rate 2` ela vira 10 s de bag.

Números e runs: seção de 08/12 do `BASELINE.md`.

## Arquivos

| Arquivo | O que faz |
|---|---|
| `test_memoria_offline.py` | Testes unitários da memória (9 casos: expiração, voto de cor, salto de odom, frame vazio, corte de 12 m) |
| `avalia_rota_bag.py` | Malha aberta num run gravado, volta 1: rota com e sem memória contra o centro do GT (desvio a 3–6 m, % sem rota a partir da pose atual, % de rota vazia) |
| `sim2d_memoria.py` | sim2d em malha fechada com descarte de detecções. Cenário A: independente. Cenário B: p_drop fixa por cone, sorteada de Beta(mu·k, (1−mu)·k). Subcomando `resumo` para comparar dois lotes |
| `run_sim2d_mem.py` | Roda o sim2d com o core do Pipeline (`antigo`) ou com o desta pasta (`novo`) |

## Cópias do código (fora do git)

Os scripts carregam primeiro `core.py`, `carNode.py`, `pathPlanning.py` e `localMemory.py` desta pasta. O `test_memoria_offline.py` e o `sim2d_memoria.py` param com `assert` se não os acharem aqui. Todos são idênticos ao commit `9ce0170`:

```
cd ~/Mapping2026/Pipeline/src/autonomous_vehicle/autonomous_vehicle
D=~/Mapping2026/Tests/Tests/replay/memoria_cones
for f in carNode.py core.py pathPlanning.py localMemory.py; do git show 9ce0170:$f > $D/$f; done
```

O `memoria_cones.patch` fica fora do git: o conteúdo dele está no `9ce0170`.

## Como rodar
```
python3 test_memoria_offline.py
source /opt/ros/humble/setup.bash
python3 avalia_rota_bag.py ~/Mapping2026/runs/20261208_133029 --mem 5.0
python3 sim2d_memoria.py run --cenario B --mu 0.40 --k 1.0 --mem 5 --out <dir> \
    --runs 60 --laps 3 --slam lc --perc-hz 3.5 --ctrl-hz 20 --act-delay 0.15 --plant fsds --jobs 6
python3 sim2d_memoria.py resumo <dir_sem> <dir_com>
```
O cenário B é calibrado sem memória, em cerca de 2,3 cones a menos de 12 m por frame. A calibração vale para as pistas de `--seed 2026`, o padrão do sim2d. Com `--seed 2027`, os mesmos parâmetros dão 2,7.
