# Duplicados no mapa congelado e trajetória fora do lock (08/12)

Dois trabalhos do mesmo dia sobre o `carNode.py` e o `core.py` do `autonomous_vehicle`. Os dois já estão no `main`, pelo PR #1 (`fix/reproject-por-volta`):
- `5812828`: reproject forçado por volta e depois do congelamento;
- `2ac34b3`: trajetória calculada fora do lock e da thread do controle.

Números e runs: seção de 08/12 do `BASELINE.md`.

## Arquivos

| Arquivo | O que faz |
|---|---|
| `salva_nos.py` | Espera o `V2_SWITCH_DONE` de um replay, aguarda 30 s de bag e salva os nós da trajetória 0 (`/trajectory_query`) em `nos_traj0.json` |
| `refaz_mapa.py` | Refaz o mapa das voltas 1–3 com os nós da trajetória 0 (ou com o GT, `--poses gt`) e mede confirmados, duplicados, RMSE e nascidos por volta. `--check` e `--snapshot N --live <run>` medem o `map_snapshot` gravado ao vivo |
| `test_reproject_offline.py` | Teste sem ROS do reproject forçado (9 casos) |
| `test_build_offline.py` | Teste sem ROS do build fora do lock (8 casos, inclusive concorrência) |
| `run_sim2d_core.py` | Roda o sim2d com o `core.py` do Pipeline (`antigo`) ou com o `core_novo.py` desta pasta (`novo`) |
| `compara_sim2d.py` | Compara duas saídas do sim2d registro a registro, ignorando os campos `*_ms` |

## Cópias do código (fora do git)

Os testes e o `run_sim2d_core.py` carregam cópias que não são versionadas aqui. Todas são idênticas a commits do `autonomous_vehicle`:

```
cd ~/Mapping2026/Pipeline/src/autonomous_vehicle/autonomous_vehicle
D=~/Mapping2026/Tests/Tests/replay/duplicados
git show e8ff2cc:carNode.py > $D/carNode_orig.py
git show 2ac34b3:carNode.py > $D/carNode_novo.py
git show 2ac34b3:core.py    > $D/core_novo.py
```

Os `.patch` (`carnode_reproject.patch` e `build_fora_do_lock.patch`) também ficam fora: o conteúdo deles está nos commits `5812828` e `2ac34b3`.

## Métrica do mapa
Só cones confirmados (3 ou mais detecções). ICP rígido 2D com raio de 3,0 m e depois de 1,0 m, e pareamento final a 1,0 m. Duplicado é um cone do GT com mais de um confirmado pareado. Com raio de 1,0 m desde o início, o ICP cai num mínimo local.

## Como rodar
```
python3 test_reproject_offline.py
python3 test_build_offline.py
python3 refaz_mapa.py --snapshot 5 --live ~/Mapping2026/runs/<run>
```
