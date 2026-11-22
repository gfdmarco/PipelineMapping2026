# Baseline 2026-11 (tag baseline-2026-11 nos 3 repositórios)

Criado em 2026-11-21 19:20.

## Ambiente
- Sistema: Ubuntu 22.04.5 LTS
- ROS 2: humble; Python: Python 3.10.12
- Cartographer: ros-humble-cartographer 2.0.9004-1jammy.20260226.010834;ros-humble-cartographer-ros 2.0.9002-1jammy.20260804.210244
- Backup completo: ~/Mapping2026-baseline-2026-11.tgz

## Como reproduzir
- Run ao vivo: cd ~/Mapping2026/Tests/Tests && ./run.sh   (FSDS aberto)
- Testes: cd ~/Mapping2026/Pipeline/src/autonomous_vehicle && python3 -m pytest test/test_conventions.py -q
- Resultado em 21/11/2026: 9 passed, 1 warning in 0.38s

## Repositórios
- ~/Mapping2026/Pipeline/src/autonomous_vehicle/autonomous_vehicle (GitHub: gfdmarco/PipelineMapping2026)
- ~/Mapping2026/SLAM/SLAM (local)
- ~/Mapping2026/Tests/Tests (local)
- Fora do git, só no backup .tgz: setup.py, package.xml e test/ do autonomous_vehicle

## Runs de referência (em ~/Mapping2026/runs, cada um com o .lua e o sbg_mock.yaml usados)
- 20261106_152737, 20261106_153358, 20261106_153930: três pistas
- 20261106_145750: validação
- 20261107_145701: 17 voltas, com bag (referência do A1)

## Números (run 20261107_145701)
- Mapa de cones congelado: erro mediano 0,10–0,11 m, 196/196 cones, 2 fantasmas, 2 cores erradas
- Erro de localização, voltas 3–10: mediana 0,35–0,66 m, p95 0,66–1,46 m
- Degradação: a partir da volta 11; fila do SLAM global chega a 2660 no fim
- Cones derrubados: 115 no total, 40 nas 10 primeiras voltas
- Tempo de volta: ~50–53 s a partir da volta 4
- Falsos fechamentos: ~10–15% das restrições por volta

## Números anteriores (três pistas + validação)
- Mapa congelado: 0,08–0,17 m
- Erro lateral p95: 0,43–0,69 m
- Falsos fechamentos: ~12%

## Replay (A1), 21/11
- Replay 1: runs/replay_20261107_145701_20261121_203941
- Replay 2: runs/replay_20261107_145701_20261121_210613
- Fila máxima do SLAM global no replay: 7 (original ao vivo: 2660). A falta de CPU não é a causa principal da degradação.
- Degradação reproduzível: err_map mediana ~6 m na volta 13 e 8 a 17 m nas voltas 14 a 16, nos dois replays.
- Voltas 17 e 18 caóticas (15 a 49 m): não usar para comparar configurações.
- Ruído entre replays, voltas 1 a 12: err_map mediana ±0,5 m; p95 ±0,5 m (até 2,5 m nas voltas 10 e 11); ate_alinhado ±0,25 m.
- err_map_alinhado(fim) oscila demais (até 6 m): não usar.
- Regra: só conta como melhora uma queda maior que 0,5 m na mediana do err_map, consistente em várias voltas.
- Comparação: python3 replay/compare_runs.py <run_a> <run_b>

## A10 v1: localização pura depois da volta 3 (replay), 22/11
- Fase A: runs/fase_a_20261107_145701_20261122_011626 (T3 = 231,5 s; voltas 1 a 3 iguais à referência)
- Fase B: runs/fase_b_20261107_145701_20261122_014626
- Referência: runs/replay_20261107_145701_20261121_203941
- err_map mediana, voltas 13 a 17: ref 6,24 / 7,89 / 9,94 / 12,93 / 48,78 m; Fase B 0,79 / 0,94 / 0,81 / 0,87 / 0,72 m.
- Voltas 4 a 12: iguais à referência dentro do ruído (±0,5 m). p95 das voltas 10 a 17: de 5 a 86 m para 1,5 a 3,2 m.
- Primeiros 10 s: mediana 1,30 m (a volta 4 tem 1,5 m também na referência; a pose inicial está OK).
- Pendências: rumo oscilando 2 a 3° entre amostras e mais saltos de map_odom; a troca foi feita numa curva (preferir reta na v2).
- Bugs corrigidos no caminho: starting_time duplicado, QoS do /clock, /tf_static pulado pelo --start-offset.
- Decisão: localização pura resolve a degradação das voltas finais. Seguir para a v2 (troca automática no pipeline).
