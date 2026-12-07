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

## Etapa 3: segundo bag e A10 v1 repetida, 22/11
- Bag 2: runs/20261122_100543 (MAX_SPEED 5 m/s, 18 voltas de 75 a 84 s, 133 DOO; ao vivo, fila máxima 10328).
- Referência: runs/replay_20261122_100543_ref. Fase A: runs/fase_a_20261122_100543 (T3 = 252,9 s). Fase B: runs/fase_b_20261122_100543.
- Replay de referência: degrada a partir da volta 9 (2,1 m), chega a 12 a 15 m nas voltas 13 e 14 e a 64 a 76 m nas voltas 15 a 17.
- Fase B: 0,49 a 0,74 m nas voltas 4 a 17; p95 de até 1,52 m; primeiros 10 s com 0,68 m.
- A degradação começa por volta de 700 s de dados nos dois bags (volta 13 a 52 s/volta; volta 9 a 78 s/volta): depende do tamanho do grafo, não do número da volta.
- Velocidade menor não reduziu os cones derrubados (133 a 5 m/s contra 115 a 12 m/s): a causa é a trajetória (Etapa 4).
- Bugs corrigidos: duplicata no resume do --start-offset (dedup_relay), ordem das esperas no fase_b_start, players do bag que sobravam após uma falha.
- Decisão: A10 v1 validada em 2 bags. Seguir para a 3B (v2 no pipeline).

## A10 v2: troca automática numa execução só (replay), 07/12
- Pasta: replay/localizacao_v2 (troca_v2.py, replay_v2.sh, compare_v2.py). Fim da volta 3 pela TF do Cartographer (sem GT), troca na reta, bag sem pausa.
- (a) finish + write_state + reinício com -load_frozen_state (trajetória 0 FROZEN). (b) finish + start_trajectory no mesmo nó (trajetória 0 FINISHED, continua otimizada).
- Runs: runs/v2_a_20261107_145701_20261207_164546, runs/v2_b_20261107_145701_20261207_170226, runs/v2_a_20261122_100543_20261207_171906, runs/v2_b_20261122_100543_20261207_174322. Referência: Fase B da v1 de cada bag.

err_map mediana (m), voltas 4 a 17:

| Volta | v1 bag 1 | a bag 1 | b bag 1 | v1 bag 2 | a bag 2 | b bag 2 |
|---|---|---|---|---|---|---|
| 4 | 1,49 | 1,31 | 0,83 | 0,68 | 0,57 | 0,73 |
| 5 | 1,41 | 1,18 | 0,91 | 0,74 | 0,58 | 0,70 |
| 6 | 1,22 | 1,12 | 0,71 | 0,72 | 0,59 | 0,72 |
| 7 | 1,36 | 1,04 | 0,88 | 0,65 | 0,54 | 0,68 |
| 8 | 1,14 | 0,68 | 0,82 | 0,70 | 0,60 | 0,73 |
| 9 | 0,84 | 0,59 | 0,67 | 0,49 | 0,44 | 0,58 |
| 10 | 1,01 | 0,76 | 0,84 | 0,60 | 0,59 | 0,69 |
| 11 | 0,87 | 0,71 | 1,00 | 0,51 | 0,48 | 0,66 |
| 12 | 0,91 | 0,63 | 1,16 | 0,64 | 0,64 | 0,69 |
| 13 | 0,79 | 0,72 | 1,03 | 0,55 | 0,57 | 0,69 |
| 14 | 0,94 | 0,90 | 1,11 | 0,51 | 0,62 | 0,59 |
| 15 | 0,81 | 0,72 | 1,11 | 0,53 | 0,70 | 0,68 |
| 16 | 0,87 | 0,90 | 1,06 | 0,57 | 0,60 | 0,60 |
| 17 | 0,72 | 0,87 | 0,83 | 0,70 | 0,65 | 0,64 |

Troca:

| | a bag 1 | a bag 2 | b bag 1 | b bag 2 |
|---|---|---|---|---|
| Tempo sem map->odom (parede) | 3,64 s | 3,70 s | 0,14 s | 0,16 s |
| Salto do map->odom | 5,04 m / 8,7° | 0,92 m / 1,2° | 1,02 m / 0,4° | 0,82 m / 0,3° |
| Erro pm x GT: último antes / 1º depois | 1,34 / 4,11 m | 0,95 / 0,44 m | 1,19 / 1,05 m | 0,93 / 0,70 m |
| Erro pm x GT: mediana [-5, 0] s / [0, +5] s | 0,72 / 2,87 m | 0,65 / 0,48 m | 0,73 / 1,07 m | 0,68 / 0,66 m |
| Deslocamento dos nós da trajetória 0, média / máx (pior momento) | 0 / 0 m | 0 / 0 m | 0,10 / 0,20 m | 0,07 / 0,14 m |
| Deslocamento dos nós da trajetória 0, média / máx (fim do bag) | 0 / 0 m | 0 / 0 m | 0,05 / 0,11 m | 0,05 / 0,09 m |
| Voltas com p95 > v1 + 0,5 m | 4 | nenhuma | 13 | 17 |

- Pelo critério original (|Δ mediana| ≤ 0,5 m), o modo b falhou no bag 1 nas voltas 4 a 6 (Δ = −0,65 / −0,51 / −0,51 m) por ficar **melhor** que a v1, não pior. O compare_v2.py passou a reprovar só quando a mediana piora mais de 0,5 m; por esse critério, os 4 runs passam.
- Decisão (07/12): modo b. Voltar ao modo a se, em outra pista ou log, o b deformar o mapa ou degradar as voltas finais; o resultado do b vem de só 2 bags.
