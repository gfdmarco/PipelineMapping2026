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
## A10 v2 ao vivo (run.sh --localizacao), 07/12

Configuração: modo b, `fsds_cartographer_janela25.lua` (`linear_search_window` = 2,5 m), `troca_v2.py` com `ao_vivo:=true troca_max_s:=1.0 esperar_voltas_carnode:=3`. Patch: `replay/localizacao_v2/run_sh.patch`. CarNode, core.py e loop_monitor sem mudança.

- Runs:
  - 20261207_222014 (8 voltas, curto)
  - 20261207_224554 (17 voltas)
- Baseline: 20261107_145701 (sem localização pura).
- Análise só de leitura dos jsonl, do `cartographer.log` e do bag (que não grava `/tf`).

### Critérios (run de 17 voltas, 20261207_224554)
| Critério | Resultado |
|---|---|
| Troca sozinha depois da volta 3, sem `V2_ABORTADA`/`V2_ERROR` | Passou. Gatilho 1,0 s depois do congelamento do mapa no CarNode (volta 3), na reta (2,1 °/s); 0,16 s de parede; sem `V2_AVISO`. No run curto: 0,74 s depois do congelamento, 0,165 s. |
| Fila do SLAM global sem crescer depois da troca | Passou. Máximo de 2 (por volta: 0) da volta 4 à 17; no run curto, máximo de 1. O baseline ao vivo chegou a 2660. |
| Voltas 13–17 perto de 1 m (alinhado) | Passou. Mediana de 0,38–0,66 m, p95 de 1,12–1,43 m; lateral com mediana de 0,19–0,29 m. O baseline teve 18–25 m. |
| Cones derrubados ≤ 115 | Passou. 18 nas 17 voltas, contra 110 do baseline nas mesmas voltas (115 no total). |
| Deslocamento da trajetória 0 | 25 registros periódicos (a cada 30 s): média de 0,016–0,051 m, máximo de 0,11–0,15 m, sem tendência. O final não foi gravado (ver pendências). |

### Erro de pose por volta, com alinhamento rígido
O frame `map` sai girado em relação ao GT. O alinhamento é uma transformação rígida única (x, y, yaw), ajustada nas voltas 2–3 sobre os `slam_status` (pm × gt):

| Run | Giro | Translação |
|---|---|---|
| 20261207_224554 | +1,18° | (−0,57; +0,04) m |
| 20261207_222014 | +1,64° | (−0,42; −0,01) m |
| 20261107_145701 | +0,58° | (−0,26; −0,10) m |

Sem alinhar, o erro fica em ~1,8–2,6 m em todas as voltas, mas é só esse giro. Os valores abaixo estão em metros e são medianas por volta. O longitudinal positivo (à frente) cresce com a velocidade (~0,1 s) e vem do atraso de amostragem do GT; o lateral é a medida confiável.

| Volta | 17 voltas: alinhado med / p95 | 17 voltas: \|lat\| med / p95 | 8 voltas: alinhado med | 8 voltas: \|lat\| med | Baseline: alinhado med | Baseline: \|lat\| med / p95 |
|---|---|---|---|---|---|---|
| 1 | 0,39 / 0,67 | 0,15 / 0,39 | 0,43 | 0,27 | 0,60 | 0,25 / 0,89 |
| 2 | 0,50 / 1,00 | 0,28 / 0,70 | 0,51 | 0,27 | 0,45 | 0,24 / 0,75 |
| 3 | 0,65 / 1,24 | 0,25 / 0,64 | 0,44 | 0,14 | 0,75 | 0,28 / 0,61 |
| 4 | 0,60 / 1,36 | 0,25 / 0,80 | 0,95 | 0,22 | 1,32 | 0,35 / 0,64 |
| 5 | 0,52 / 1,16 | 0,21 / 0,48 | 0,88 | 0,19 | 1,14 | 0,30 / 0,89 |
| 6 | 0,52 / 1,17 | 0,20 / 0,54 | 0,89 | 0,33 | 1,75 | 0,41 / 1,15 |
| 7 | 0,67 / 1,20 | 0,25 / 0,74 | 0,81 | 0,11 | 1,38 | 0,24 / 0,94 |
| 8 | 0,57 / 1,15 | 0,27 / 0,56 | 0,96 | 0,16 | 1,53 | 0,44 / 1,30 |
| 9 | 0,69 / 1,90 | 0,21 / 1,30 | – | – | 1,33 | 0,45 / 1,17 |
| 10 | 0,60 / 1,20 | 0,19 / 0,69 | – | – | 2,37 | 0,47 / 2,40 |
| 11 | 0,50 / 1,24 | 0,19 / 0,65 | – | – | 12,12 | 2,06 / 15,58 |
| 12 | 0,55 / 1,20 | 0,18 / 0,49 | – | – | 10,67 | 2,61 / 17,72 |
| 13 | 0,41 / 1,12 | 0,20 / 0,46 | – | – | 21,53 | 5,61 / 29,23 |
| 14 | 0,53 / 1,12 | 0,29 / 0,66 | – | – | 24,69 | 10,46 / 37,44 |
| 15 | 0,57 / 1,43 | 0,19 / 0,47 | – | – | 25,24 | 9,14 / 45,28 |
| 16 | 0,66 / 1,40 | 0,22 / 0,81 | – | – | 18,47 | 9,18 / 37,22 |
| 17 | 0,38 / 1,25 | 0,22 / 0,55 | – | – | 19,21 | 7,58 / 32,39 |

### Cones derrubados por volta (referee)
| Volta | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 | 16 | 17 | Total |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 20261207_224554 | 1 | 2 | 2 | 1 | 0 | 0 | 0 | 0 | 4 | 4 | 0 | 0 | 0 | 0 | 0 | 3 | 1 | 18 |
| 20261207_222014 | 7 | 1 | 3 | 0 | 0 | 5 | 0 | 0 | – | – | – | – | – | – | – | – | – | 16 (8 voltas) |
| 20261107_145701 | 3 | 13 | 0 | 1 | 3 | 4 | 6 | 4 | 2 | 4 | 9 | 1 | 10 | 6 | 7 | 17 | 20 | 110 (+5 na 18) |

A contagem por volta do `analyze_runs` dá 0, porque não usa o referee. Só o total dele está certo.

### Troca
| | 20261207_222014 | 20261207_224554 |
|---|---|---|
| finish → porta aberta | 0,162 s | 0,161 s |
| pm parado (CarNode, 20 Hz) | +0,06 a +0,11 s | +0,06 a +0,11 s |
| Salto (nó L da traj. 0 → pose inicial da traj. 1, contra o GT nos carimbos) | +0,04 m long., −0,02 m lat., −0,07° | +0,09 m long., −0,03 m lat., +0,01° |
| Controle −2…+3 s contra o mesmo trecho nas voltas 5 e 6 | sem degrau: \|Δdireção\| máx. 0,063 (0,063–0,091), \|xtrack\| máx. 0,67 (0,60–0,64) | sem degrau: \|Δdireção\| máx. 0,054 (0,052–0,068), \|xtrack\| máx. 0,68 (0,61–0,63) |
| Rota local / fallback | 0 / 0 | 0 / 0 |

O freio logo depois da troca é excesso de velocidade: o `v_tgt` sobe com a trajetória reconstruída na volta 3. O mesmo freio aparece no mesmo ponto das voltas 5 e 6.

### Mapa de cones congelado (volta 3)
A métrica é a do `analyze_runs`: só cones confirmados, raio de 1,0 m, alinhamento por ICP nos cones.

| Run | Erro do mapa | Cones reais duplicados | Nascidos depois da volta 1 | Giro (ICP) |
|---|---|---|---|---|
| 20261207_224554 | 0,36 m | 10 | 9 | +1,30° |
| 20261207_222014 | 0,32 m | 23 | 27 | +1,85° |
| 20261107_145701 | 0,11 m | 0 | 2 | +0,96° |

O mapa da volta 1 é bom nos três runs (0,21 / 0,40 / 0,47 m). Ele piora na volta 2, quando detecções a 0,6–1,6 m dos cones da volta 1 passam o `ASSOC_DIST` de 1,2 m e viram cones novos. No run 222014, isso fez a reconstrução da trajetória falhar na volta 2 (`folga_baixa`).

**A causa não está identificada.** O lua com janela de 2,5 m, a porta e o acaso ainda não foram separados.

Giro do mapa em 5 runs ao vivo (voltas 2–3):

| Run | Giro | Com `--localizacao`? |
|---|---|---|
| 20261023_115613 | +1,56° | não |
| 20261107_145701 | +0,58° | não |
| 20261122_100543 | −0,36° | não |
| 20261207_222014 | +1,64° | sim |
| 20261207_224554 | +1,18° | sim |

O giro não tem relação com o tempo entre o 1º submapa e o carro começar a andar (0,19 a 2,47 s; r = −0,07).

### Pendências
- **O Ctrl+C perde a consulta final da trajetória 0.**
  - rclpy e rclcpp instalam o próprio tratador de SIGINT. Assim, o Ctrl+C chega direto ao Cartographer e à troca, mesmo os dois rodando em segundo plano no `run.sh`.
  - Nos dois runs, a troca já tinha saído quando o `cleanup` rodou, e não há `deslocamento_traj0_final`.
  - Por enquanto, encerre fechando a janela do map_viewer.
  - Correção a estudar: grupo de processos próprio (`set -m`) para a troca e o Cartographer, como já é feito com o bag.
- **Um aborto deixa ~2,6 s sem pose nova.** Esse é o tempo medido com o mock: orçamento de 1 s, mais a consulta, mais o reenvio em ordem do que ficou retido, a ~5 ms por mensagem. Durante esse tempo o CarNode segue com a última pose `map`.
- **Watchdog de idade da TF `map` no próprio CarNode antes do carro real.** Hoje a parada segura depende do vigia do `run.sh` (SIGINT no CarNode, que aplica brake=1.0). Sem a porta, a pose `map` fica parada por até 30 s, o tempo de cache da TF.
- **Duplicatas no mapa congelado e giro maior (1,2–1,6° contra −0,4–1,6° sem a flag).** Rodar alguns runs curtos com e sem `--localizacao`, e o replay offline com os dois lua, para separar a janela de 2,5 m, a porta e o acaso.
- Ao fim do run 222014, o FSDS travou (345,15). Os `map_odom_jump` > 2 m a partir de 345,6 são artefato: a odometria da INS simulada continuou mudando com o pm parado.
## Duplicados, trajetória fora do lock e memória de cones (ao vivo e sim2d), 08/12

Três mudanças no `autonomous_vehicle`, todas já no `main`:

| Commit | O que faz | Scripts e testes |
|---|---|---|
| `5812828` | Reproject forçado nas voltas 1–3 e 10 s depois do congelamento | `replay/duplicados/` |
| `2ac34b3` | Trajetória do TRACK calculada fora do lock e da thread do controle | `replay/duplicados/` |
| `9ce0170` | Memória curta de cones na rota local (`local_memory_s` = 5.0 no CarNode) | `replay/memoria_cones/` |

Os dois primeiros entraram pelo PR #1 e o terceiro pelo PR #2. Todos os runs ao vivo abaixo usam `run.sh --localizacao` (A10 v2, modo b).

### Runs de 08/12

| Run | Pista | Código | Voltas | TRACK | Derrubados (referee) | Mapa final: confirmados / duplicados / RMSE |
|---|---|---|---|---|---|---|
| 20261208_121754 | TrainingMap | + `5812828` | 5 | pre_lap1 | 11 | 196 / 0 / 0,152 m |
| 20261208_131458 | TrainingMap | + `2ac34b3` | 5 | pre_lap1 | 14 | 197 / 0 / 0,141 m |
| 20261208_132401 | TrainingMap | + `2ac34b3` | 5 | volta 1 | 7 | 196 / 0 / 0,124 m |
| 20261208_133029 | CompetitionDayMap1 | + `2ac34b3`, sem memória | 2 | nunca | 27 (10 na volta 1) | 118 de 174 / 0 / 0,362 m |
| 20261208_141655 | CompetitionDayMap1 | + `9ce0170` | 5 | pre_lap1 | 8 (0 na volta 1) | 174 de 174 / 0 / 0,083 m |
| 20261208_142237 | TrainingMap | + `9ce0170` | 6 | pre_lap1 | 4 (0 na volta 1) | 196 / 0 / 0,108 m |

- **Métrica do mapa:** a do `refaz_mapa.py --snapshot N`, no último `map_snapshot` do run. Conta só os confirmados, com ICP em dois passos (3,0 m e depois 1,0 m) e pareamento a 1,0 m.
- **Derrubados:** contagem do referee no fim do run. Inclui os cones derrubados depois da última volta, na frenagem.
- **Troca v2:** foi automática nos 5 runs que chegaram à volta 3, sem `V2_ABORTADA` nem `V2_ERROR`. O `finish_ok` veio 0,55–0,81 s depois do congelamento. O 133029 não chegou à volta 3 e não trocou.

### Duplicados no mapa congelado

- **Problema:** em 07/12, o mapa congelado tinha 23 cones duplicados (222014) e 10 (224554), contra 0 no 20261107_145701.
- **Causa confirmada:** as detecções são posicionadas com a TF ao vivo, e o erro só sai num `_reproject`. Depois da troca, a trajetória 0 para e o `_reproject` não dispara mais.
- **Prova offline** (`refaz_mapa.py`, run 20261207_222014, voltas 1–3):

| Mapa | Confirmados | Duplicados | RMSE |
|---|---|---|---|
| Gravado ao vivo (`--check`) | 223 | 23 | 0,323 m |
| Refeito com os nós da trajetória 0, janela de 2,5 m e de 7 m | — | 0 | 0,13 m |
| Controle com `/gt/odom` (`--poses gt`) | 197 | 0 | 0,048 m |

- **Correção (`5812828`):**
  - um `_reproject` forçado ao fechar as voltas 1, 2 e 3, e outro 10 s depois do congelamento;
  - o pedido não se perde se a consulta falhar, vier vazia ou o `_reproject` lançar exceção;
  - detecção depois do último nó usa a TF no carimbo; detecção antes do primeiro nó é ignorada;
  - o evento `map_reprojected` ganhou `motivo`, `duracao_ms`, `n_tf` e `n_ignoradas`.
- **Teste offline:** `test_reproject_offline.py`, 9 casos OK.
- **Ao vivo:** 0 duplicados nos 6 runs com o patch. Nos 5 que chegaram à volta 3, aparecem os 4 motivos (`volta_1..3` e `pos_congelamento`). Não houve `reproject_fail`.
- **Duração dos reprojects:** 39–154 ms.
- **Prazo de 10 s:** o `pos_congelamento` veio 10,0–11,3 s depois do `finish_ok`, então cobriu a troca em todos os runs.

### Trajetória fora do lock

- **Problema (run 121754):** o `_try_build` segurava o `self.lock` por 150–240 ms. Depois de cada `traj_build` de volta em TRACK, o controle ficou de 0,20 a 0,27 s sem comando. O maior intervalo de `ctl` no run foi de 0,31 s, e a direção saltou 0,50 na reprojeção da volta 3.
- **Correção (`2ac34b3`):**
  - o build foi dividido em `prepare_build` (com lock), `compute_build` (sem lock, no cg_slam, com uma instância própria do `GlobalPlanner`) e `apply_build` (com lock, só a troca);
  - em TRACK, o fechamento de volta só registra o pedido, e o worker espera 0,3 s e o reproject pendente;
  - o resultado é descartado e refeito se o mapa ou a volta mudarem durante o cálculo;
  - um `slam_lock` serializa o `_on_trajectory` e o worker;
  - `MultiThreadedExecutor(num_threads=4)`;
  - em EXPLORE e no sim2d nada muda.
- **Testes:**
  - `test_build_offline.py`: 8 casos OK, inclusive `_on_trajectory` e worker em threads diferentes;
  - sim2d com o core antigo e com o novo: 60 de 60 runs idênticos (30 no cenário padrão e 30 no tipo FSDS).
- **Ao vivo:** o critério é nenhum intervalo de `ctl` acima de 0,15 s até 1 s depois de cada `traj_build` em TRACK.

| Run | Maior intervalo depois de um build | Maior intervalo no run |
|---|---|---|
| 121754 (antes) | 0,268 s | 0,307 s |
| 131458 | 0,064 s | 0,132 s |
| 132401 | 0,077 s | 0,147 s |
| 141655 | 0,080 s | 0,136 s |
| 142237 | 0,063 s | 0,108 s |

Nenhum `traj_build_erro`, `traj_build_sem_reproject` ou `traj_build_descartado`.

**Mudança para quem compara runs:** uma volta seguida de reproject agora gera um único `traj_build` (`lapN`), no lugar de `lapN` mais `loop_closure`. O `analyze_runs.py` conta menos builds sem que nada tenha piorado.

### Memória de cones na rota local

- **Problema (run 133029, CompetitionDayMap1):** 59% dos frames da volta 1 tinham até 2 cones a menos de 12 m. O carro derrubou cones num S, o mapa ficou com buraco (118 de 174 cones) e nunca entrou em TRACK.
- **Bags, volta 1, malha aberta** (`avalia_rota_bag.py`, sem → com memória de 5 s):

| | 222014 | 133029 | 141655 |
|---|---|---|---|
| cones a menos de 12 m por frame | 3,07 | 2,32 | 3,23 |
| sem rota (< 3 m, a partir da pose atual) | 8,8% → 5,5% | 13,6% → 12,1% | 4,8% → 2,7% |
| rota vazia | 2,2% → 0 | 6,6% → 0 | 0,3% → 0 |
| desvio a 3–6 m, mediana | 0,147 → 0,067 m | 0,223 → 0,068 m | 0,091 → 0,058 m |
| desvio a 3–6 m, p95 | 0,982 → 0,135 m | 1,015 → 0,383 m | 0,856 → 0,091 m |
| rota fora da pista | 2,8% → 1,1% | 2,2% → 0,4% | 4,4% → 2,7% |

- **Sim2d em malha fechada, 60 sementes** (`--seed 2026`, 3 voltas, `--slam lc --perc-hz 3.5 --ctrl-hz 20 --act-delay 0.15 --plant fsds`):
  - calibração feita sem memória e congelada antes da comparação;
  - A: p = 0,42, o que dá 2,33 cones por frame;
  - B: Beta(mu = 0,40, k = 1,0), o que dá 2,32 cones por frame e 24% dos cones com menos de 3 detecções.

| | A sem | A com | B sem | B só projeção (0,1 s) | B com (5 s) |
|---|---|---|---|---|---|
| derrubados na volta 1 (soma) | 1466 | 31 | 1336 | 179 | 89 |
| % de runs em TRACK | 80% | 100% | 45% | 90% | 82% |
| off_track + stuck | 9 | 0 | 27 | 2 | 6 |

- **Critérios combinados, todos atendidos:**
  - no B, com memória: menos derrubados, mais runs em TRACK e menos falhas;
  - no 133029: o % sem rota e o p95 caem;
  - no 222014: nada piora.
- **Investigação do B: a memória de 5 s não perde para a projeção pura.** Nas 60 sementes, o mem5 ficou abaixo da janela de 0,1 s em TRACK (82% contra 90%) e em falhas (6 contra 2). Com 200 sementes novas (`--seed 2026` → `2027`, mesmos parâmetros), a diferença não se repete:

| B, 200 sementes (`--seed 2027`) | 0,1 s | 5 s |
|---|---|---|
| derrubados na volta 1 (soma) | 560 | 283 |
| % de runs em TRACK | 82,5% | 84,0% |
| off_track + stuck | 13 | 10 |
| runs que falham só nesta janela | 12 | 9 (McNemar p = 0,66) |
| runs em TRACK só nesta janela | 14 | 17 (p = 0,72) |

  - Nas 60 sementes, a diferença também não era significativa: 5 runs falharam só no mem5 e 1 só no 0,1 s (p = 0,22).
  - O mem5 derruba metade dos cones da projeção pura nas duas amostras.
  - **Ressalva:** nas pistas da `--seed 2027`, os mesmos parâmetros dão 2,7 cones por frame, e não 2,3. Esta amostra é um pouco mais fácil que a calibrada.
- **Mecanismo das falhas (o mesmo nas duas janelas):** nos 5 runs reproduzidos que falharam só no mem5, o carro sai por um destes dois caminhos.
  - **Rota curta:** numa curva, o planejador recebe poucos cones, por exemplo um cone ao lado do carro e outros a mais de 12 m. A rota sai com 2 pontos e 0,14–0,70 m nos casos vistos. O controle mira no último ponto e o esterço satura (t040, t041, t051 e t020).
  - **Rota vazia:** o controle mantém o último esterço (`Controller.compute`, `no_path`), com o freio a 0,3. No t019, o carro fica parado assim até o `stuck`.
  - **Frequência nos 200 runs:**
    - rota com menos de 1 m: 0,73% dos frames da volta 1 com 0,1 s e 1,30% com 5 s;
    - sem rota: 3,90% e 0,75%;
    - esterço saturado: 6,6% e 4,1%.
  - A memória troca frames sem rota por frames com rota curta. As duas coisas saturam o esterço, e o saldo é favorável à memória.
- **Ao vivo:**

| | 133029 (sem memória) | 141655 (com) | 142237 (com) |
|---|---|---|---|
| Pista | CompetitionDayMap1 | CompetitionDayMap1 | TrainingMap |
| Volta 1: sem rota / esterço saturado | 6,7% / 14,4% | 0% / 0% | 0% / 0% |
| Derrubados na volta 1 | 10 | 0 | 0 |
| TRACK | nunca | pre_lap1 | pre_lap1 |
| Cones de memória por frame na volta 1 | – | 1,20 | 1,16 |
| `local_memory_reset` | – | 0 | 0 |

  - **Ressalva:** o 141655 teve uma percepção mais densa que o 133029: 3,23 contra 2,32 cones a menos de 12 m por frame, e 24% contra 59% dos frames com até 2. A configuração da ponte era a mesma. Parte da diferença pode ser efeito, porque um carro fora da linha vê menos cones. Por isso, o 141655 não repete a condição difícil do 133029. A melhora em malha aberta no bag 133029 é a evidência mais direta.

### Pendências

- **Memória:**
  - repetir o CompetitionDayMap1 com a percepção esparsa do 133029;
  - o cone ao lado do carro e a mira no último ponto de uma rota curta (`_singleSidePath` e `Controller`) são o caminho comum das falhas no sim2d, com ou sem memória. É um candidato a mudança de abordagem no planejador ou no controle, não a ajuste da memória;
  - o `plan_ms` inclui a memória: não comparar esse campo com runs antigos;
  - sem pose odom no carimbo, o frame entra com a pose atual.
- **Trajetória fora do lock** (revisão de 08/12, não corrigidos no `2ac34b3`):
  - medir o atraso do controle com o `buildTrajectory` real em outra thread (GIL), no PC e na Jetson;
  - uma exceção no `prepare_build` ou no `apply_build` ainda derruba o nó;
  - uma volta nova entre a leitura do pedido e o `prepare_build` gera um build a mais;
  - uma consulta sem resposta deixa o `query_pending` preso para sempre (pré-existente);
  - o `_build_failed` usa a constante `REPROJECT_FAIL_LOG_S`.
- **Reproject:** o prazo de 10 s do `pos_congelamento` conta do congelamento, mas a troca espera uma reta. Conferir em outra pista (ver o README da `localizacao_v2`).
- **Deslocamento da trajetória 0:** no 142237, depois da troca, chegou a 0,31–0,35 m (máximo). Nos outros runs de 08/12 foi de 0,03–0,20 m, e em 07/12 de 0,05–0,15 m. Com o mapa congelado, isso não chega ao mapa de cones.
- **Continuam abertas** (de 07/12): o Ctrl+C perde a consulta final, o aborto deixa ~2,6 s sem pose e falta o watchdog de TF no CarNode.
## Duplicados, trajetória fora do lock e memória de cones (ao vivo e sim2d), 08/12

Três mudanças no `autonomous_vehicle`, todas já no `main`:

| Commit | O que faz | Scripts e testes |
|---|---|---|
| `5812828` | Reproject forçado nas voltas 1–3 e 10 s depois do congelamento | `replay/duplicados/` |
| `2ac34b3` | Trajetória do TRACK calculada fora do lock e da thread do controle | `replay/duplicados/` |
| `9ce0170` | Memória curta de cones na rota local (`local_memory_s` = 5.0 no CarNode) | `replay/memoria_cones/` |

Os dois primeiros entraram pelo PR #1 e o terceiro pelo PR #2. Todos os runs ao vivo abaixo usam `run.sh --localizacao` (A10 v2, modo b).

### Runs de 08/12

| Run | Pista | Código | Voltas | TRACK | Derrubados (referee) | Mapa final: confirmados / duplicados / RMSE |
|---|---|---|---|---|---|---|
| 20261208_121754 | TrainingMap | + `5812828` | 5 | pre_lap1 | 11 | 196 / 0 / 0,152 m |
| 20261208_131458 | TrainingMap | + `2ac34b3` | 5 | pre_lap1 | 14 | 197 / 0 / 0,141 m |
| 20261208_132401 | TrainingMap | + `2ac34b3` | 5 | volta 1 | 7 | 196 / 0 / 0,124 m |
| 20261208_133029 | CompetitionDayMap1 | + `2ac34b3`, sem memória | 2 | nunca | 27 (10 na volta 1) | 118 de 174 / 0 / 0,362 m |
| 20261208_141655 | CompetitionDayMap1 | + `9ce0170` | 5 | pre_lap1 | 8 (0 na volta 1) | 174 de 174 / 0 / 0,083 m |
| 20261208_142237 | TrainingMap | + `9ce0170` | 6 | pre_lap1 | 4 (0 na volta 1) | 196 / 0 / 0,108 m |

- **Métrica do mapa:** a do `refaz_mapa.py --snapshot N`, no último `map_snapshot` do run. Conta só os confirmados, com ICP em dois passos (3,0 m e depois 1,0 m) e pareamento a 1,0 m.
- **Derrubados:** contagem do referee no fim do run. Inclui os cones derrubados depois da última volta, na frenagem.
- **Troca v2:** foi automática nos 5 runs que chegaram à volta 3, sem `V2_ABORTADA` nem `V2_ERROR`. O `finish_ok` veio 0,55–0,81 s depois do congelamento. O 133029 não chegou à volta 3 e não trocou.

### Duplicados no mapa congelado

- **Problema:** em 07/12, o mapa congelado tinha 23 cones duplicados (222014) e 10 (224554), contra 0 no 20261107_145701.
- **Causa confirmada:** as detecções são posicionadas com a TF ao vivo, e o erro só sai num `_reproject`. Depois da troca, a trajetória 0 para e o `_reproject` não dispara mais.
- **Prova offline** (`refaz_mapa.py`, run 20261207_222014, voltas 1–3):

| Mapa | Confirmados | Duplicados | RMSE |
|---|---|---|---|
| Gravado ao vivo (`--check`) | 223 | 23 | 0,323 m |
| Refeito com os nós da trajetória 0, janela de 2,5 m e de 7 m | — | 0 | 0,13 m |
| Controle com `/gt/odom` (`--poses gt`) | 197 | 0 | 0,048 m |

- **Correção (`5812828`):**
  - um `_reproject` forçado ao fechar as voltas 1, 2 e 3, e outro 10 s depois do congelamento;
  - o pedido não se perde se a consulta falhar, vier vazia ou o `_reproject` lançar exceção;
  - detecção depois do último nó usa a TF no carimbo; detecção antes do primeiro nó é ignorada;
  - o evento `map_reprojected` ganhou `motivo`, `duracao_ms`, `n_tf` e `n_ignoradas`.
- **Teste offline:** `test_reproject_offline.py`, 9 casos OK.
- **Ao vivo:** 0 duplicados nos 6 runs com o patch. Nos 5 que chegaram à volta 3, aparecem os 4 motivos (`volta_1..3` e `pos_congelamento`). Não houve `reproject_fail`.
- **Duração dos reprojects:** 39–154 ms.
- **Prazo de 10 s:** o `pos_congelamento` veio 10,0–11,3 s depois do `finish_ok`, então cobriu a troca em todos os runs.

### Trajetória fora do lock

- **Problema (run 121754):** o `_try_build` segurava o `self.lock` por 150–240 ms. Depois de cada `traj_build` de volta em TRACK, o controle ficou de 0,20 a 0,27 s sem comando. O maior intervalo de `ctl` no run foi de 0,31 s, e a direção saltou 0,50 na reprojeção da volta 3.
- **Correção (`2ac34b3`):**
  - o build foi dividido em `prepare_build` (com lock), `compute_build` (sem lock, no cg_slam, com uma instância própria do `GlobalPlanner`) e `apply_build` (com lock, só a troca);
  - em TRACK, o fechamento de volta só registra o pedido, e o worker espera 0,3 s e o reproject pendente;
  - o resultado é descartado e refeito se o mapa ou a volta mudarem durante o cálculo;
  - um `slam_lock` serializa o `_on_trajectory` e o worker;
  - `MultiThreadedExecutor(num_threads=4)`;
  - em EXPLORE e no sim2d nada muda.
- **Testes:**
  - `test_build_offline.py`: 8 casos OK, inclusive `_on_trajectory` e worker em threads diferentes;
  - sim2d com o core antigo e com o novo: 60 de 60 runs idênticos (30 no cenário padrão e 30 no tipo FSDS).
- **Ao vivo:** o critério é nenhum intervalo de `ctl` acima de 0,15 s até 1 s depois de cada `traj_build` em TRACK.

| Run | Maior intervalo depois de um build | Maior intervalo no run |
|---|---|---|
| 121754 (antes) | 0,268 s | 0,307 s |
| 131458 | 0,064 s | 0,132 s |
| 132401 | 0,077 s | 0,147 s |
| 141655 | 0,080 s | 0,136 s |
| 142237 | 0,063 s | 0,108 s |

Nenhum `traj_build_erro`, `traj_build_sem_reproject` ou `traj_build_descartado`.

**Mudança para quem compara runs:** uma volta seguida de reproject agora gera um único `traj_build` (`lapN`), no lugar de `lapN` mais `loop_closure`. O `analyze_runs.py` conta menos builds sem que nada tenha piorado.

### Memória de cones na rota local

- **Problema (run 133029, CompetitionDayMap1):** 59% dos frames da volta 1 tinham até 2 cones a menos de 12 m. O carro derrubou cones num S, o mapa ficou com buraco (118 de 174 cones) e nunca entrou em TRACK.
- **Bags, volta 1, malha aberta** (`avalia_rota_bag.py`, sem → com memória de 5 s):

| | 222014 | 133029 | 141655 |
|---|---|---|---|
| cones a menos de 12 m por frame | 3,07 | 2,32 | 3,23 |
| sem rota (< 3 m, a partir da pose atual) | 8,8% → 5,5% | 13,6% → 12,1% | 4,8% → 2,7% |
| rota vazia | 2,2% → 0 | 6,6% → 0 | 0,3% → 0 |
| desvio a 3–6 m, mediana | 0,147 → 0,067 m | 0,223 → 0,068 m | 0,091 → 0,058 m |
| desvio a 3–6 m, p95 | 0,982 → 0,135 m | 1,015 → 0,383 m | 0,856 → 0,091 m |
| rota fora da pista | 2,8% → 1,1% | 2,2% → 0,4% | 4,4% → 2,7% |

- **Sim2d em malha fechada, 60 sementes** (`--seed 2026`, 3 voltas, `--slam lc --perc-hz 3.5 --ctrl-hz 20 --act-delay 0.15 --plant fsds`):
  - calibração feita sem memória e congelada antes da comparação;
  - A: p = 0,42, o que dá 2,33 cones por frame;
  - B: Beta(mu = 0,40, k = 1,0), o que dá 2,32 cones por frame e 24% dos cones com menos de 3 detecções.

| | A sem | A com | B sem | B só projeção (0,1 s) | B com (5 s) |
|---|---|---|---|---|---|
| derrubados na volta 1 (soma) | 1466 | 31 | 1336 | 179 | 89 |
| % de runs em TRACK | 80% | 100% | 45% | 90% | 82% |
| off_track + stuck | 9 | 0 | 27 | 2 | 6 |

- **Critérios combinados, todos atendidos:**
  - no B, com memória: menos derrubados, mais runs em TRACK e menos falhas;
  - no 133029: o % sem rota e o p95 caem;
  - no 222014: nada piora.
- **Investigação do B: a memória de 5 s não perde para a projeção pura.** Nas 60 sementes, o mem5 ficou abaixo da janela de 0,1 s em TRACK (82% contra 90%) e em falhas (6 contra 2). Com 200 sementes novas (`--seed 2026` → `2027`, mesmos parâmetros), a diferença não se repete:

| B, 200 sementes (`--seed 2027`) | 0,1 s | 5 s |
|---|---|---|
| derrubados na volta 1 (soma) | 560 | 283 |
| % de runs em TRACK | 82,5% | 84,0% |
| off_track + stuck | 13 | 10 |
| runs que falham só nesta janela | 12 | 9 (McNemar p = 0,66) |
| runs em TRACK só nesta janela | 14 | 17 (p = 0,72) |

  - Nas 60 sementes, a diferença também não era significativa: 5 runs falharam só no mem5 e 1 só no 0,1 s (p = 0,22).
  - O mem5 derruba metade dos cones da projeção pura nas duas amostras.
  - **Ressalva:** nas pistas da `--seed 2027`, os mesmos parâmetros dão 2,7 cones por frame, e não 2,3. Esta amostra é um pouco mais fácil que a calibrada.
- **Mecanismo das falhas (o mesmo nas duas janelas):** nos 5 runs reproduzidos que falharam só no mem5, o carro sai por um destes dois caminhos.
  - **Rota curta:** numa curva, o planejador recebe poucos cones, por exemplo um cone ao lado do carro e outros a mais de 12 m. A rota sai com 2 pontos e 0,14–0,70 m nos casos vistos. O controle mira no último ponto e o esterço satura (t040, t041, t051 e t020).
  - **Rota vazia:** o controle mantém o último esterço (`Controller.compute`, `no_path`), com o freio a 0,3. No t019, o carro fica parado assim até o `stuck`.
  - **Frequência nos 200 runs:**
    - rota com menos de 1 m: 0,73% dos frames da volta 1 com 0,1 s e 1,30% com 5 s;
    - sem rota: 3,90% e 0,75%;
    - esterço saturado: 6,6% e 4,1%.
  - A memória troca frames sem rota por frames com rota curta. As duas coisas saturam o esterço, e o saldo é favorável à memória.
- **Ao vivo:**

| | 133029 (sem memória) | 141655 (com) | 142237 (com) |
|---|---|---|---|
| Pista | CompetitionDayMap1 | CompetitionDayMap1 | TrainingMap |
| Volta 1: sem rota / esterço saturado | 6,7% / 14,4% | 0% / 0% | 0% / 0% |
| Derrubados na volta 1 | 10 | 0 | 0 |
| TRACK | nunca | pre_lap1 | pre_lap1 |
| Cones de memória por frame na volta 1 | – | 1,20 | 1,16 |
| `local_memory_reset` | – | 0 | 0 |

  - **Ressalva:** o 141655 teve uma percepção mais densa que o 133029: 3,23 contra 2,32 cones a menos de 12 m por frame, e 24% contra 59% dos frames com até 2. A configuração da ponte era a mesma. Parte da diferença pode ser efeito, porque um carro fora da linha vê menos cones. Por isso, o 141655 não repete a condição difícil do 133029. A melhora em malha aberta no bag 133029 é a evidência mais direta.

### Pendências

- **Memória:**
  - repetir o CompetitionDayMap1 com a percepção esparsa do 133029;
  - o cone ao lado do carro e a mira no último ponto de uma rota curta (`_singleSidePath` e `Controller`) são o caminho comum das falhas no sim2d, com ou sem memória. É um candidato a mudança de abordagem no planejador ou no controle, não a ajuste da memória;
  - o `plan_ms` inclui a memória: não comparar esse campo com runs antigos;
  - sem pose odom no carimbo, o frame entra com a pose atual.
- **Trajetória fora do lock** (revisão de 08/12, não corrigidos no `2ac34b3`):
  - medir o atraso do controle com o `buildTrajectory` real em outra thread (GIL), no PC e na Jetson;
  - uma exceção no `prepare_build` ou no `apply_build` ainda derruba o nó;
  - uma volta nova entre a leitura do pedido e o `prepare_build` gera um build a mais;
  - uma consulta sem resposta deixa o `query_pending` preso para sempre (pré-existente);
  - o `_build_failed` usa a constante `REPROJECT_FAIL_LOG_S`.
- **Reproject:** o prazo de 10 s do `pos_congelamento` conta do congelamento, mas a troca espera uma reta. Conferir em outra pista (ver o README da `localizacao_v2`).
- **Deslocamento da trajetória 0:** no 142237, depois da troca, chegou a 0,31–0,35 m (máximo). Nos outros runs de 08/12 foi de 0,03–0,20 m, e em 07/12 de 0,05–0,15 m. Com o mapa congelado, isso não chega ao mapa de cones.
- **Continuam abertas** (de 07/12): o Ctrl+C perde a consulta final, o aborto deixa ~2,6 s sem pose e falta o watchdog de TF no CarNode.
