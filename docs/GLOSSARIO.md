# Glossário do Mapeamento

Termos e siglas do `mapping_cartographer` para quem chega agora. Cada entrada diz o que é, para que serve e onde está no código. Os números são os valores da `main` em 10/12/2026, já com a Fase 6, item 1 (localização pura como padrão). Se o código mudar, o código vence: confira e corrija aqui.

Se um termo não estiver aqui ou a explicação não bater com o código, avise. As definições e os critérios dos testes T0 a T4 estão em [`TESTES.md`](TESTES.md).

## Índice

- [Roadmap](#roadmap): [atividades A0 a A11](#atividades-a0-a-a11-roadmap-v1), [Etapas](#etapas-do-roadmap-roadmap-v2), [Fases da Etapa 4](#fases-da-etapa-4), [R0 a R3 e B1 a B4](#r0-a-r3-e-b1-a-b4), [Fases da migração](#fases-da-migração-etapa-6), [Fases A e B](#fase-a-e-fase-b-a10-v1), [A1](#a1), [A10](#a10), [T0 a T4](#t0-t1-t2-t3-e-t4), [PR 1A a 1D e passos 1.x](#pr-1a-a-1d-e-passos-1x-etapa-4)
- [SLAM e localização](#slam-e-localização): [Cartographer](#cartographer), [frames map, odom e base_link](#frames-map-odom-e-base_link), [TF map->odom](#tf-map-odom), [pm, po e gt](#pm-po-e-gt), [loop closure](#loop-closure), [localização pura](#localização-pura), [A10 v1 e v2](#a10-v1-e-a10-v2), [modo a e modo b](#modo-a-e-modo-b), [trajetória 0 e trajetória 1](#trajetória-0-e-trajetória-1), [troca_v2 e porta](#troca_v2-e-porta), [janela de 2,5 m](#janela-de-25-m), [min_score](#min_score), [os três .lua](#os-três-lua), [cloud_leveler](#cloud_leveler), [ground_filter](#ground_filter), [odom2d](#odom2d), [INS e sbg_mock](#ins-e-sbg_mock), [fila do SLAM global](#fila-do-slam-global)
- [Mapa de cones](#mapa-de-cones): [contrato dos cones](#contrato-dos-cones), [cones confirmados e tentativos](#cones-confirmados-e-tentativos), [cor geométrica](#cor-geométrica), [congelamento do mapa](#congelamento-do-mapa-freeze_after_laps), [reproject](#reproject), [detecções](#detecções), [memória de cones](#memória-de-cones-local_memory_s), [duplicados e fantasmas](#duplicados-e-fantasmas)
- [Planejamento e controle](#planejamento-e-controle): [Mission](#mission), [EXPLORE e TRACK](#explore-e-track), [rota local](#rota-local), [trajetória global](#trajetória-global-rota-global), [track_fallback](#track_fallback), [TRACK_MAX_XTRACK](#track_max_xtrack), [xtrack](#xtrack), [aggr](#aggr-e-aggressiveness_per_lap), [v_cap](#v_cap), [min_speed e max_speed](#min_speed-e-max_speed), [max_lat_acc, max_lon_acc e max_lon_dec](#max_lat_acc-max_lon_acc-e-max_lon_dec), [folga](#folga-e-obs_folga_min), [PlannerParams](#plannerparams-e-planner_simyaml), [detector de volta](#detector-de-volta), [portão laranja](#portão-laranja-e-linha-de-chegada), [watchdog](#watchdog), [pure pursuit e PID](#pure-pursuit-e-pid)
- [Testes e análise](#testes-e-análise): [FSDS](#fsds), [referee](#referee), [doo](#doo-cones-derrubados), [mapping_engine](#mapping_engine), [run](#run), [bag](#bag), [replay](#replay), [sim2d](#sim2d), [offline](#offline-testsoffline), [lote](#lote-rodar_lotesh), [launch files](#launch-files-simlaunchpy-e-slamlaunchpy), [YAML dos nós](#yaml-dos-nós-config), [esperar_topico e fim_troca](#esperar_topico-e-fim_troca), [resumo.tsv](#resumotsv), [voltas.csv](#voltascsv), [codigo_alterado](#codigo_alterado), [err_map](#err_map-err_map_alinhado-e-ate_alinhado), [erro lateral](#erro-lateral-e-longitudinal), [RMSE do mapa](#rmse-do-mapa), [ruído entre replays](#ruído-entre-replays), [baseline](#baseline), [Fase B da v1 como referência](#fase-b-da-v1-como-referência)
- [Logs e eventos](#logs-e-eventos): [arquivos .jsonl](#arquivos-jsonl-e-telemetria), [run_start e run_end](#run_start-e-run_end), [frame e ctl](#frame-e-ctl), [lap_closed](#lap_closed), [lap_check e lap_check_pose](#lap_check-e-lap_check_pose), [mode_switch](#mode_switch), [traj_build e motivos](#traj_build-e-seus-motivos-reason), [traj_build_fail](#traj_build_fail), [map_frozen, map_reprojected e map_snapshot](#map_frozen-map_reprojected-e-map_snapshot), [lap_summary](#lap_summary), [slam_status, loop_closure e map_odom_jump](#slam_status-loop_closure-e-map_odom_jump), [cones_contrato](#cones_contrato), [sentinelas da troca](#sentinelas-da-troca-v2_)

---

## Roadmap

### Atividades A0 a A11 (roadmap v1)

O roadmap v1 (17/11) lista as **atividades** A0 a A11. Os números são **identificadores, não ordem**.

| Atividade | O que é |
|---|---|
| A0 | Git e baseline |
| A1 | [Replay](#a1) |
| A2 | Grade × cones |
| A3 | Contrato com a Percepção (ver [contrato dos cones](#contrato-dos-cones)) |
| A4 e A6 | Percepção real no FSDS |
| A5 | Landmarks |
| A7 | `mapping_ws` |
| A8 | Bags reais |
| A9 | EKF |
| A10 | [Localização pura depois da volta 3](#a10): v1 em duas fases no replay, v2 com troca automática numa execução só |
| A11 | Margem da trajetória |

### Etapas do roadmap (roadmap v2)

O roadmap v2 (22/11) organiza o trabalho em **etapas, que estão em ordem**:

| Etapa | O que é | Onde aparece |
|---|---|---|
| 0 | A0: git e baseline | `docs/BASELINE.md` (tag `baseline-2026-11`) |
| 1 | A1: replay validado | `docs/BASELINE.md`, seção "Replay (A1)" |
| 2 | A10 v1 no primeiro bag (`20261107_145701`) | `docs/BASELINE.md`, seção "A10 v1" |
| 3 | A10 v1 no segundo bag (`20261122_100543`) | `docs/BASELINE.md`, seção "Etapa 3" |
| 3B | A10 v2: a localização pura unida ao pipeline | `docs/BASELINE.md`, seções "A10 v2"; `src/slam/mapping_slam/` |
| 4 | Trajetória e planejador, em 8 [fases](#fases-da-etapa-4). O BASELINE conclui que a causa dos cones derrubados é a trajetória e a deixa para a Etapa 4. Começa depois dos testes da migração | cabeçalhos de `tests/rodar_lote.sh` e `tests/analysis/tabela_voltas.py`; `tests/unitarios/test_planner_*.py` |
| 5 | Contrato de cones Percepção → Mapeamento (`PoseArray` com carimbo), aplicado no CarNode pelo PR #3 | `docs/INTERFACES.md`, `tests/unitarios/test_contrato_offline.py` |
| 6 | Migração do `Mapping2026` para `mapping_cartographer` + `mapping_engine`, de 08/12 | `PLANO_MIGRACAO.md` (local, fora do git) e as notas no topo do `docs/BASELINE.md` e dos `docs/registros/` |

Cuidado: "Fase" tem três sentidos no projeto. Há as [fases da Etapa 4](#fases-da-etapa-4), as [fases da migração](#fases-da-migração-etapa-6) e as [Fases A e B da A10 v1](#fase-a-e-fase-b-a10-v1).

### Fases da Etapa 4

A Etapa 4 tem 8 fases, numeradas de 0 a 7:

- **Fases 0 e 1:** concluídas.
- **Fase 2:** baseline, em 10/12. São os lotes do [`rodar_lote.sh`](#lote-rodar_lotesh), que medem o planejador antes de mexer nele.
- **Fases 3 a 7:** ficam para 2027.

Os commits da Etapa 4 numeram os passos como 1.0 a 1.14 (ver [PR 1A a 1D](#pr-1a-a-1d-e-passos-1x-etapa-4)).

### R0 a R3 e B1 a B4

Itens do roadmap para a trajetória:

- **R0:** curvatura mínima com a TPH.
- **R1:** random forest como modelo substituto. Prevê os cones derrubados e o tempo por volta a partir dos parâmetros do planejador e da pista.
- **R2 e R3:** aprendizado por reforço (RL), para 2027.
- **B1 a B4:** bifurcações condicionais do roadmap.

### Fases da migração (Etapa 6)

As fases do `PLANO_MIGRACAO.md`, que é um arquivo local da raiz e fica fora do git, no `.gitignore`:

| Fase | O que faz |
|---|---|
| 0 | Preparo (Gabriel) |
| 1 | Montar a estrutura nova (pipeline, tests com histórico, SLAM) |
| 2 | Caminhos dinâmicos: nada de caminho fixo; a raiz sai de `.mapping_root` ou `MAPPING_ROOT` |
| 3 | `mapping_engine` (FSDS, `fsds`, `settings.json`, YOLO) |
| 4 | Documentação |
| 5 | Testes [T0 a T4](TESTES.md) |
| 6 | Launch files e pacotes, um PR por item. Item 1 (mergeado em 10/12, PR #10): remover o caminho antigo de cones (`Float32MultiArray`, `cones_msg:=array`, `use_internal_perception`) e tornar a localização pura o padrão. Item 2 (mergeado em 10/12, PR #12): `slam` e `simulacao` viraram os pacotes `mapping_slam` e `mapping_simulacao`, e `telemetry.py`/`ground_filter.py` ficaram numa cópia só, no `autonomous_vehicle`. Item 3: launch files, em dois PRs: `fase6/launch` (mergeado em 10/12, PR #14: `slam.launch.py`, `sim.launch.py`, `rodar_simulacao.sh` e `rodar_lote.sh` chamando o launch) e depois `fase6/replay-launch` (`replay.launch.py`). Item 4: constantes para YAML. Limite: 19/12 |

### Fase A e Fase B (A10 v1)

As duas execuções separadas da [A10 v1](#a10-v1-e-a10-v2). A **Fase A** mapeia e pausa o bag no fim da volta 3, que é detectado pelo GT. A **Fase B** recomeça o bag com `--start-offset` e o Cartographer em localização pura. Os runs ficam em `runs/fase_a_*` e `runs/fase_b_*`. O `fase_b_20261107_145701_20261122_014626` é a referência do `compare_v2.py`.

- Onde: `docs/registros/localizacao_v1.md`, `src/slam/mapping_slam/fase_b_start.py`.
- Atenção: no BASELINE, "T3 = 231,5 s" na Fase A é o **instante do fim da volta 3**, não o teste [T3](TESTES.md#t3-ao-vivo-5-voltas-cada).

### A1

A [atividade](#atividades-a0-a-a11-roadmap-v1) de replay, que virou a Etapa 1 ("replay validado", 21/11). Mostrou que a degradação das voltas finais se repete no replay e que a falta de CPU não é a causa principal: a fila máxima foi 7 no replay, contra 2660 ao vivo.

- Onde: `docs/BASELINE.md`, seção "Replay (A1), 21/11".

### A10

A [atividade](#atividades-a0-a-a11-roadmap-v1) "localização pura depois da volta 3": mapear nas voltas 1 a 3 e depois só localizar no mapa pronto. Ele teve duas versões, a [v1 e a v2](#a10-v1-e-a10-v2): a v1 ocupou as Etapas 2 e 3, e a v2, a Etapa 3B.

- Onde: `docs/BASELINE.md` (seções "A10 v1" e "A10 v2"), `src/slam/mapping_slam/`.

### T0, T1, T2, T3 e T4

Os testes de validação criados para a migração (Etapa 6, Fase 5). O plano também os pede em cada item da Fase 6:

- **T0:** pastas antigas desligadas.
- **T1:** testes sem simulador.
- **T2:** replay. Passa se nenhuma volta de 4 a 17 piorar mais de 0,5 m na mediana do [err_map](#err_map-err_map_alinhado-e-ate_alinhado).
- **T3:** ao vivo, 5 voltas, TrainingMap e CompetitionMap1.
- **T4:** o Arthur roda tudo sem perguntar nada.

Comandos e critérios completos: [`docs/TESTES.md`](TESTES.md).

### PR 1A a 1D e passos 1.x (Etapa 4)

Os commits da Etapa 4 citam os passos 1.0 a 1.14, entregues nos PRs 1A a 1D:

- **1A:** `PlannerParams` e gabarito do `GlobalPlanner`.
- **1B:** `planner_sim.yaml` e `--params`/`--mapa` no `rodar_simulacao.sh`.
- **1C:** telemetria dos runs: `run_start` com planner e commit, e `lap_summary`.
- **1D:** `tabela_voltas.py`.

As revisões viram commits "revisão do PR 1X, item N".

- Onde: `git log`, `tests/unitarios/test_planner_params.py` ("Etapa 4, PR 1A"), `tests/unitarios/test_planner_yaml.py` ("PR 1B").

---

## SLAM e localização

### Cartographer

O SLAM do Google (Cartographer 2D), que monta o mapa de ocupação a partir do LiDAR e da odometria e publica a TF `map → odom`. Roda sem IMU (`use_imu_data = false`). O **SLAM local** junta as nuvens em submapas; o **SLAM global** (pose graph) procura [loop closures](#loop-closure) e otimiza o grafo.

- Onde: `src/slam/config/*.lua` (ver [os três .lua](#os-três-lua)); sobe no `tests/rodar_simulacao.sh` como `cartographer_node`. Versão em uso: `cartographer` 2.0.9004 e `cartographer_ros` 2.0.9002 (`docs/BASELINE.md`, "Ambiente").

### Frames map, odom e base_link

Os três referenciais do mundo. Todos seguem o REP-103/ENU: x e y em metros, y positivo à **esquerda** e yaw anti-horário a partir de +x.

- **`base_link`:** o carro. No contrato dos cones, x = frente e y = esquerda.
- **`odom`:** o referencial da odometria da INS. É contínuo (não salta), mas acumula deriva.
- **`map`:** o referencial do SLAM. Corrige a deriva, mas pode saltar quando o Cartographer otimiza.

A árvore de TFs é `map → odom` (Cartographer) → `base_link` (INS: SBG no carro, `sbg_mock` na simulação). Por dentro, o pipeline usa `[lateral, frente]` com lateral positivo à **direita**. As conversões ficam só no `frames.py`.

- Onde: `src/pipeline/autonomous_vehicle/autonomous_vehicle/frames.py` (`car_to_world`, `world_to_car`, `yaw_from_quat`), skill `ros2-mapeamento`.
- Exemplo (do `frames.py`): com o carro na origem olhando para +x, um cone 1 m à direita e 5 m à frente (`[lateral=+1, frente=5]`) fica no mundo em (x = 5, y = −1).

### TF map->odom

A correção do SLAM: quanto o `map` está deslocado em relação ao `odom`. Quem publica é o Cartographer. Quando ela salta, a pose `map` do carro salta junto (evento [`map_odom_jump`](#slam_status-loop_closure-e-map_odom_jump)). A regra do projeto é consultar a TF **no carimbo da medição**, não em "agora".

- Onde: `CarNode.get_pose(reference_frame, stamp)` no `carNode.py`.

### pm, po e gt

São campos dos eventos com pose `[x, y, yaw]`:

- **pm:** pose do carro no frame `map` (SLAM).
- **po:** pose no frame `odom` (INS).
- **gt:** ground truth, a pose real que o FSDS publica em `/gt/odom`. Só existe no simulador; é usada para medir, nunca para decidir.

Exemplo: "erro pm x GT de 0,9 m" quer dizer que a pose do SLAM estava a 0,9 m da pose real.

- Onde: evento `frame` (`pm`, `po`) em `core.py` (`Mission.step`); evento `slam_status` (`gt`) em `tests/monitores/loop_monitor.py`.

### Loop closure

Duas coisas com o mesmo nome:

1. **No Cartographer:** ele reconhece um trecho já visto, cria uma restrição entre trajetórias ou submapas e otimiza o grafo. Isso corrige a deriva e pode fazer a TF `map→odom` saltar. O `loop_monitor` registra cada aumento de restrições inter como evento `loop_closure`.
2. **No CarNode:** o motivo `loop_closure` de um [`traj_build`](#traj_build-e-seus-motivos-reason), que é a trajetória refeita depois de um [reproject](#reproject) em TRACK.

- Onde: `tests/monitores/loop_monitor.py`; `carNode.py` (`_reproject`, que chama `mission.request_build(now, "loop_closure")`).

### Localização pura

O modo do Cartographer em que ele para de criar submapas novos e só se localiza no mapa já feito. Resolve a degradação das voltas finais: no run de 17 voltas, o erro das voltas 13 a 17 caiu de 18–25 m para 0,38–0,66 m. Ver [A10](#a10).

- Onde: `src/slam/config/fsds_cartographer_localization.lua` (`pure_localization_trimmer`), `src/slam/mapping_slam/troca_v2.py`.
- Desde a Fase 6, item 1 (10/12), é o **padrão** do `tests/rodar_simulacao.sh`: todo run troca sozinho depois da volta 3. A antiga opção `--localizacao` agora dá erro, e o `rodar_lote.sh` não tem mais `--sem-localizacao`. Se a troca abortar antes do finish, o run avisa e segue mapeando. A coluna `localizacao` do [voltas.csv](#voltascsv) diz se cada volta foi feita na maior parte em localização pura.

### A10 v1 e A10 v2

As duas versões da [A10](#a10):

- **v1 (22/11):** duas execuções ([Fase A e Fase B](#fase-a-e-fase-b-a10-v1)), com o fim da volta 3 detectado pelo GT. Só serve para replay.
- **v2 (07/12):** troca automática numa execução só, com o bag tocando sem parar. Decide só pela pose do Cartographer, sem GT, e por isso funciona ao vivo. Feita pelo [`troca_v2.py`](#troca_v2-e-porta).

- Onde: `docs/registros/localizacao_v1.md`, `src/slam/README.md`.

### Modo a e modo b

Os dois desenhos da troca na v2 (`--modo a|b` do `rodar_replay_localizacao.sh`, parâmetro `modo` do `troca_v2.py`):

- **Modo a:** `finish_trajectory` + `write_state` + reinício do Cartographer com `-load_frozen_state`. A [trajetória 0](#trajetória-0-e-trajetória-1) fica FROZEN e o carro passa segundos sem `map->odom`.
- **Modo b:** `finish_trajectory` + `start_trajectory` no mesmo nó. A trajetória 0 fica FINISHED e continua sendo otimizada; o carro passa ~0,1–0,3 s sem `map->odom`. **É o que vale desde 07/12**, e o único que roda ao vivo.

- Onde: `src/slam/README.md`, seção "Os dois desenhos".

### Trajetória 0 e trajetória 1

No Cartographer, a **trajetória 0** é a do mapeamento (voltas 1 a 3) e a **trajetória 1** é a da localização pura, que começa na troca. O CarNode consulta a trajetória 0 a cada 2 s para o [reproject](#reproject). Depois da troca, os nós da trajetória 0 quase não se movem (0,03–0,35 m nos runs de 08/12).

- Onde: `carNode.py` (`_ask_trajectory`, `TrajectoryQuery(trajectory_id=0)`); `troca_v2.py`.

### troca_v2 e porta

O `troca_v2.py` faz a troca automática da A10 v2. Ele funciona como uma **porta**: repassa as nuvens e a odometria de `/mapping/*` para `/v2/*`, que é o que o Cartographer lê, e segura os dados durante a troca para entregá-los em ordem depois.

- **Quando troca:** depois do 3º cruzamento da largada, medido pela TF `map->base_link` (afastou-se mais de 50 m e voltou a menos de 5 m, três vezes), e só numa **reta**: taxa de giro abaixo de 8 °/s mantida por 0,5 s. Se não achar reta em 40 m, troca assim mesmo. Esses limiares ficam no `troca_v2.yaml` ([YAML dos nós](#yaml-dos-nós-config)).
- **Ao vivo:** sobe em todo `rodar_simulacao.sh` com `modo:=b ao_vivo:=true troca_max_s:=1.0 esperar_voltas_carnode:=3` (0 com `--no-car`).
- Se a troca abortar antes do finish, o run segue mapeando ([sentinela](#sentinelas-da-troca-v2_) `V2_ABORTADA`).

- Onde: `src/slam/mapping_slam/troca_v2.py`, `src/slam/config/troca_v2.yaml`, `tests/rodar_simulacao.sh`, `tests/rodar_replay_localizacao.sh`.

### Janela de 2,5 m

O apelido do parâmetro `POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 2.5` (m). É o tamanho da busca local dos loop closures; o padrão do lua de mapeamento é 7 m. Com 7 m, 11–15% dos vínculos entre as trajetórias 1 e 0 casavam o cone vizinho (erros de ~3,5–4,7 m e ~7,3–8,7 m, um e dois espaçamentos de cone). O risco conhecido: uma pose inicial com erro acima de 2,5 m deixa de ser corrigida pela busca local.

- Onde: `src/slam/config/fsds_cartographer_janela25.lua`, `src/slam/README.md` ("Teste: janela de busca de 2,5 m").

### min_score

A nota mínima para o Cartographer aceitar um loop closure. Valor: **0,80**. Junto com outros pesos do pose graph, veio de um algoritmo genético (`tests/offline/ga.py`, que tem os genes `max_constraint_distance`, `linear_search_window` e `min_score`).

- Onde: `POSE_GRAPH.constraint_builder.min_score` em `src/slam/config/fsds_cartographer.lua`.

### Os três .lua

Ficam em `src/slam/config/`:

- `fsds_cartographer.lua`: o lua de mapeamento original. Hoje só o `rodar_replay.sh` e o `rodar_replay_localizacao.sh` sem `--lua` o usam. Desde a Fase 6 ele não sobe mais nos runs ao vivo.
- `fsds_cartographer_janela25.lua`: cópia do anterior com a [janela de 2,5 m](#janela-de-25-m). É o lua de mapeamento de **todo run ao vivo** (voltas 1 a 3, antes da troca) e o do T2.
- `fsds_cartographer_localization.lua`: cópia completa com `pure_localization_trimmer` e `publish_tracked_pose`. É o lua da localização pura.

O `rodar_simulacao.sh` copia os dois que valem (janela25 e localization) para a pasta do run. Valores comuns: `min_z` = 0,05 m, `max_z` = 0,6 m (a faixa de altura que entra no scan) e `optimize_every_n_nodes` = 40. Mudança num `.lua` passa pelo `tests/offline/` (regra do `CLAUDE.md`).

### cloud_leveler

O nó que **nivela a nuvem do LiDAR** pelo plano do chão antes do Cartographer. Lê a nuvem crua (`fsdsLidar3D` no FSDS), ajusta o plano do chão em cada nuvem e publica em `/mapping/points_level` com o z de cada ponto trocado pela altura acima do chão. Serve porque a arfagem e a rolagem levantam o chão distante para dentro da faixa `min_z`/`max_z`, e aí o mapa gira: dezenas de metros de erro sem nivelar, menos de 1 m nivelando. Parâmetros: `lidar_z` = 0,55 m (a medir no carro), `in_topic`, `out_topic` e `max_range`. Se o ajuste falhar, sai o evento `level_fail`.

- Onde: `src/pipeline/autonomous_vehicle/autonomous_vehicle/cloud_leveler.py`.

### ground_filter

O algoritmo usado pelo `cloud_leveler`: ajusta z = a·x + b·y + c por mínimos quadrados com rejeição iterativa (o chão é ~98% da nuvem) e troca o z pela altura acima desse plano. Cópia única no `autonomous_vehicle` desde a Fase 6, item 2; a ponte do FSDS importa de lá.

- Onde: `level_cloud` em `src/pipeline/autonomous_vehicle/autonomous_vehicle/ground_filter.py`.

### odom2d

O nó que republica a odometria da INS (`/imu/odometry`) em `/mapping/odom_2d` com z = 0 e só o yaw. O Cartographer 2D sem IMU usava a variação de roll e pitch para "nivelar" a nuvem e girava o mapa: 17,6 m de erro com a odometria crua, 0,48 m com só o yaw.

- Onde: `src/pipeline/autonomous_vehicle/autonomous_vehicle/odom2d.py`.

### INS e sbg_mock

A **INS** é o sensor inercial com GPS do carro, um SBG Ellipse2-D. Ela publica `/imu/odometry` e a TF `odom → base_link`. Na simulação, o **`sbg_mock.py`** faz o papel do driver, com os mesmos tópicos e TFs. O modelo de erro é escolhido por `INS_ERROR`: `ins` (padrão, erros do Ellipse2-D), `drift` (deriva antiga) ou `gt` (perfeita). O CarNode freia se ficar mais de `ins_timeout_s` = 0,2 s sem INS (evento `ins_stale`).

- Onde: `src/simulacao/mapping_simulacao/sbg_mock.py` e `src/simulacao/config/sbg_mock.yaml`; `docs/TESTE_FSDS.md`, seção "INS".

### Fila do SLAM global

O número de itens esperando processamento no pose graph do Cartographer: o `N` da linha `Remaining work items in queue: N` do `cartographer.log` (`pose_graph_2d.cc`). Quando cresce sem parar, o SLAM global ficou para trás: chegou a 2660 no run `20261107_145701` sem localização pura, e ficou em até 2 com a A10 v2. É usado como critério no BASELINE e no README.

---

## Mapa de cones

### Contrato dos cones

O formato em que a Percepção entrega os cones ao Mapeamento: `geometry_msgs/PoseArray` no tópico `/lidar_node/cones` (FSDS) ou `/lidar_node/final_array` (carro).

- `header.stamp` é o instante da captura e `header.frame_id` é `base_link` no FSDS (`zed_link` no carro).
- `poses[i].position`: x = frente (m), y = **esquerda** (m) e z = cor (0 azul, 1 amarelo, 2 laranja grande, 3 laranja pequeno).
- QoS `qos_profile_sensor_data`. Lista vazia quer dizer "não há cones" e mantém o [watchdog](#watchdog) vivo.

- Onde: `docs/INTERFACES.md`; `CarNode._cb_cones_pa` no `carNode.py`.

### Cones confirmados e tentativos

O mapa global de cones (`ConeMapper`, frame `map`) guarda cada cone com a quantidade de vezes que ele foi visto (`hits`):

- **Confirmado:** visto pelo menos `CONFIRM_HITS` = **3** vezes. Só esses entram no planejador global, para que um fantasma de 1 frame não entre no Delaunay.
- **Tentativo:** visto menos vezes. Aparece nos contadores como `map_tentative`.

Uma detecção a menos de `ASSOC_DIST` = 1,2 m de um cone existente conta como o mesmo cone. Detecções a mais de `MAX_MAP_RANGE` = 12 m não entram.

- Onde: `src/pipeline/autonomous_vehicle/autonomous_vehicle/coneMapper.py` (`confirmed()`, `counts()`).

### Cor geométrica

A cor final de cada cone combina o voto da percepção com a geometria: azul fica à **esquerda** e amarelo à **direita** do sentido de percurso. A geometria vale um voto extra de peso 0,5·votos + 1. Os laranjas não mudam.

- Onde: `ConeMapper.apply_side` no `coneMapper.py`.

### Congelamento do mapa (freeze_after_laps)

Ao **fechar a volta N** (`freeze_after_laps` = **3** no CarNode; 0 = nunca), o mapa de cones congela. Detecções de voltas seguintes não entram mais, nem no reproject. O motivo, segundo o código: o mapa melhora até a volta 3 (erro alinhado de 0,65 → 0,36 → 0,20 m) e depois só acumula risco. Gera o evento [`map_frozen`](#map_frozen-map_reprojected-e-map_snapshot). Não confundir com o `freeze_map_in_track` (padrão `False`), que congelaria ao entrar em TRACK.

- Onde: parâmetros `freeze_after_laps` e `freeze_map_in_track` no `carNode.py`; `Mission._freeze_map` no `core.py`.

### Reproject

O CarNode **refaz o mapa de cones** com as poses otimizadas pelo Cartographer. Ele guarda todas as [detecções](#detecções) com o carimbo, consulta a trajetória 0 a cada 2 s e, quando algum nó se moveu mais de `reproject_min_move_m` = 0,3 m, reposiciona cada detecção pela pose daquele instante.

- Também é forçado ao fechar as voltas 1, 2 e 3 e 10 s depois do congelamento (`reproject_after_freeze_s`).
- Com o mapa congelado, só entram as detecções de antes do congelamento.
- Em TRACK, depois de um reproject, a trajetória é refeita (motivo `loop_closure`).

- Onde: `carNode.py` (`_ask_trajectory`, `_handle_trajectory`, `_reproject`, `_request_reproject`); evento `map_reprojected` (campos `motivo`, `duracao_ms`, ...).

### Detecções

A lista `self.detections` do CarNode: cada frame de cones com o carimbo da captura, os cones no frame do carro e a volta em que foram vistos. É a matéria-prima do reproject.

- Onde: `CarNode._cb_cones_pa` no `carNode.py`.

### Memória de cones (local_memory_s)

A memória curta para a **rota local**: os cones vistos nos últimos `local_memory_s` = **5,0 s** (frame `odom`) entram no planejador local junto com os do frame atual. Não mexe no mapa global. Resolveu o run em que a percepção esparsa deixava o carro sem rota (`20261208_133029`). Para desligar: `local_memory_s:=0.0` (o Humble recusa o inteiro 0).

- Onde: `localMemory.py` (`LocalConeMemory`); parâmetro `local_memory_s` no `carNode.py`; `docs/registros/memoria_cones.md`.

### Duplicados e fantasmas

- **Duplicado:** o mesmo cone real aparece duas vezes no mapa, normalmente porque uma detecção ficou a mais de 1,2 m (`ASSOC_DIST`) da posição anterior. A correção de 08/12 foi o reproject forçado (commit `5812828`).
- **Fantasma:** um cone no mapa que não existe no GT ("cones sem par no GT" no README).

- Onde: medidos por `tests/replay/refaz_mapa.py`; `docs/registros/duplicados.md`.

---

## Planejamento e controle

### Mission

A máquina de estados do pipeline, **sem ROS**. O CarNode e o sim2d chamam exatamente o mesmo código. A cada frame recebe cones, pose `map`, pose `odom` e velocidade e devolve direção, acelerador e freio.

- Onde: `src/pipeline/autonomous_vehicle/autonomous_vehicle/core.py` (`Mission.step`, `Mission.control_step`).

### EXPLORE e TRACK

Os dois modos da missão:

- **EXPLORE:** a primeira volta. O carro segue a [rota local](#rota-local) montada só com os cones vistos e constrói o mapa global de cones.
- **TRACK:** com a [trajetória global](#trajetória-global-rota-global) pronta, o carro a segue com o perfil de velocidade. A cada volta, a trajetória é refeita com mais [agressividade](#aggr-e-aggressiveness_per_lap). O controle roda num timer próprio de 20 Hz (`track_control_hz`, no `planner_sim.yaml`).

A troca EXPLORE→TRACK acontece quando um [`traj_build`](#traj_build-e-seus-motivos-reason) dá certo, normalmente o `pre_lap1`, pouco antes de cruzar a linha. Se falhar, o carro continua em EXPLORE e tenta de novo a cada `RETRY_PERIOD` = 2,0 s. Gera o evento [`mode_switch`](#mode_switch).

- Onde: `core.py` (constantes `EXPLORE`, `TRACK`; `Mission.apply_build`).

### Rota local

O caminho curto à frente do carro, montado a cada frame só com os cones vistos: triangulação de Delaunay e pontos médios entre azul e amarelo, no frame do carro. Usada em EXPLORE e como reserva no TRACK ([track_fallback](#track_fallback)).

- Onde: `pathPlanning.py` (`PathPlanner`; `MAX_EDGE_LENGTH` = 7,0 m, `HALF_WIDTH` = 1,75 m).

### Trajetória global (rota global)

O laço fechado da pista inteira, calculado com o mapa de **cones confirmados**:

1. Pontos médios entre os cones.
2. Encadeamento do laço.
3. Otimização da linha conforme a agressividade.
4. Perfil de velocidade.

É publicada em `/mapping/global_path`. No TRACK, o carro segue a "janela" dessa trajetória à frente dele (`localWindow`).

- Onde: `globalPlanning.py` (`GlobalPlanner.buildTrajectory`, `GlobalTrajectory.localWindow`).

### track_fallback

O evento e o mecanismo de reserva do TRACK. Se não há pose `map` (`reason=sem_pose_map`) ou o carro está a mais de [`TRACK_MAX_XTRACK`](#track_max_xtrack) da trajetória (`reason=xtrack`), o frame usa a rota local.

- Onde: `Mission._track_route` no `core.py`.

### TRACK_MAX_XTRACK

O limite de distância do carro à trajetória global no TRACK. Valor: **3,0 m**. Acima disso, o frame cai para a rota local. A ideia é que um afastamento tão grande indica localização ruim ou mapa errado.

- Onde: constante em `core.py`.

### xtrack

A distância (m) do carro ao ponto mais próximo da trajetória global, que o código chama de "erro lateral". Aparece nos eventos `frame` e `ctl`.

- Onde: quarto valor de retorno de `GlobalTrajectory.localWindow` (`globalPlanning.py`).

### aggr e aggressiveness_per_lap

A **agressividade** (`aggr`, de 0 a 1) com que a trajetória global é montada:

- 0 = linha central e velocidade mínima;
- 1 = linha otimizada e velocidade máxima.

Ela sobe `aggressiveness_per_lap` = **0,25** a cada volta completada: `aggr = min(1, 0,25 × max(0, voltas_fechadas − 1))`.

Exemplo: o build da volta 1 sai com aggr 0, o da volta 2 com 0,25, o da volta 3 com 0,5 e, a partir da volta 5, com 1,0.

- Onde: `Mission.prepare_build` no `core.py`; campo `aggressiveness_per_lap` do `PlannerParams`; coluna `aggr` do [voltas.csv](#voltascsv) (vazia nas voltas EXPLORE).

### v_cap

O teto de velocidade do perfil para uma dada agressividade: `v_cap = min_speed + aggr × (max_speed − min_speed)`.

Exemplo: com 4,5 e 12,0 m/s, aggr 0 dá 4,5 m/s e aggr 0,25 dá 6,375 m/s (o `v_max` 6,38 dos builds `lap2`).

- Onde: `GlobalPlanner._speedProfile` no `globalPlanning.py`.

### min_speed e max_speed

Os limites do perfil de velocidade da trajetória global: `min_speed` = **4,5 m/s** (agressividade 0) e `max_speed` = **12,0 m/s** (teto com agressividade 1). Não confundir com o `TARGET_SPEED` = 4,5 m/s do `control.py`.

- Onde: `PlannerParams` (`planner_params.py`) e `planner_sim.yaml`.

### max_lat_acc, max_lon_acc e max_lon_dec

As acelerações que limitam o perfil de velocidade:

- `max_lat_acc` = **6,0 m/s²** (lateral): a velocidade numa curva de curvatura κ é no máximo √(max_lat_acc/κ);
- `max_lon_acc` = **4,0 m/s²** (para frente);
- `max_lon_dec` = **6,0 m/s²** (frenagem).

- Onde: `PlannerParams` e `GlobalPlanner._speedProfile`.

### folga e obs_folga_min

A **folga** é a menor distância entre a trajetória global e um cone azul ou amarelo. Cada build grava esse valor como `folga_min_m`. Se ficar abaixo de `min_traj_clearance` = **0,9 m**, a trajetória é recusada (`traj_build_fail` com `fail=folga_baixa`) e o carro fica com a anterior. No [voltas.csv](#voltascsv), `obs_folga_min` é a `folga_min_m` da trajetória em uso no fim da volta, vazia nas voltas EXPLORE.

Não confundir com o `safety_margin` = 0,9 m, que é a distância mínima até o cone além da meia largura do carro e é usada na otimização da linha. Também não confundir com o `FOLGA_S` = 2,0 s do `tabela_voltas.py`, que é uma tolerância de tempo entre o referee e o carNode.

- Onde: `GlobalPlanner.buildTrajectory` no `globalPlanning.py`; `acrescentar_trajetoria` no `tests/analysis/tabela_voltas.py`.

### PlannerParams e planner_sim.yaml

O `PlannerParams` é o objeto imutável com os 9 parâmetros ajustáveis do planejador global: `safety_margin`, `min_traj_clearance`, `min_smooth_corridor`, as três acelerações, `min_speed`, `max_speed` e `aggressiveness_per_lap`. O `planner_sim.yaml` traz os mesmos valores como parâmetros `planner.*` do CarNode, lidos uma vez na subida (`rodar_simulacao.sh --params <yaml>`). Desde a Fase 6 (item 4), o mesmo arquivo traz também os outros parâmetros de ajuste do CarNode (ver [YAML dos nós](#yaml-dos-nós-config)). Todo valor precisa de ponto decimal (6.0, não 6), e um valor incoerente derruba o nó com `ValueError`.

- Onde: `src/pipeline/autonomous_vehicle/autonomous_vehicle/planner_params.py`, `src/pipeline/autonomous_vehicle/config/planner_sim.yaml`, `tests/unitarios/test_planner_*.py`.

### Detector de volta

Há dois contadores:

- **`LapDetector` (EXPLORE):** fecha a volta quando o carro volta à pose de largada (ou ao [portão laranja](#portão-laranja-e-linha-de-chegada)). Parâmetros: `min_distance_traveled_m` = 30 m, `position_threshold_m` = 6 m, `heading_threshold_deg` = 30° e `rearm_distance_m` = 12 m.
- **`ProgressCounter` (TRACK):** conta voltas pelo avanço ao longo da trajetória global, porque a pose absoluta pode derivar.

O evento [`lap_closed`](#lap_closed) diz qual dos dois fechou a volta (`method`).

- Onde: `core.py` (`LapDetector`, `ProgressCounter`).

### Portão laranja e linha de chegada

A linha de chegada é o centro do primeiro par de cones **laranja grande** visto: pelo menos `GATE_MIN_CONES` = 2 no mesmo frame, a menos de `GATE_RANGE` = 6 m. Quando ele é encontrado, sai o evento `gate_found`.

- Onde: `Mission.step`, passo 0, no `core.py`.

### Watchdog

A parada de segurança do CarNode: se ficar mais de `cones_timeout_s` = 0,5 s sem cones novos (ou 2,0 s em TRACK, `track_stale_s`), ele freia (evento `cones_stale`). O mesmo vale para a INS (`ins_timeout_s` = 0,2 s).

- Onde: `CarNode._watchdog` no `carNode.py`.

### Pure pursuit e PID

O controle:

- **Pure pursuit** para a direção: mira num ponto da rota à distância de *lookahead*, de 4 a 5 m e até 9 m em reta.
- **PID** para a velocidade (acelerador e freio).

- Onde: `control.py` (`VehicleController`; `WHEELBASE` = 1,55 m, `MAX_STEER_DEG` = 25°).

---

## Testes e análise

### FSDS

Formula Student Driverless Simulator, o simulador em que tudo roda hoje. Fornece LiDAR, câmera, GT e o [referee](#referee). As pistas são `TrainingMap`, `CompetitionMapTestday1` a `3`, `CompetitionMap1` a `3` e `CustomMap`. No `docs/BASELINE.md` e nos `docs/registros/`, o `CompetitionMap1` aparece com o nome antigo "CompetitionDayMap1".

- Onde: no [`mapping_engine`](#mapping_engine); a ponte com o ROS é `src/simulacao/mapping_simulacao/main.py`.

### referee

O juiz do FSDS: conta voltas, tempos e cones derrubados. A ponte lê o referee e grava os eventos `referee` (1 Hz) e [`lap_summary`](#lap_summary) no `fsdsBridge.jsonl`.

- Onde: `src/simulacao/mapping_simulacao/main.py`, `src/simulacao/mapping_simulacao/lap_summary.py`.

### doo (cones derrubados)

**Down Or Out**, termo da Formula Student: cone derrubado ou fora da posição. É o contador do referee do FSDS (`doo_counter`). Aparece como `doo` (acumulado), `doo_lap` (na volta), `doo_total` e `doo_apos_ultima_volta` (derrubados depois da última volta completa, normalmente na frenagem). Como o referee só dá o acumulado, quando duas voltas fecham na mesma leitura os cones vão para a primeira e a linha sai com `ambiguo=True`.

- Onde: `src/simulacao/mapping_simulacao/lap_summary.py`, `src/simulacao/mapping_simulacao/main.py`; coluna `cones_volta` do [voltas.csv](#voltascsv).

### mapping_engine

O repositório irmão, que fica ao lado do `mapping_cartographer` ou no caminho de `MAPPING_ENGINE_DIR`. Tem o FSDS, a biblioteca `fsds`, o `settings.json`, o modelo YOLO e o `instalar.sh`.

- Onde: `README.md`, seção `MAPPING_ENGINE_DIR`.

### run

Uma execução ao vivo no FSDS ou um replay. Cada um ganha uma pasta `runs/<data_hora>/` com os `.jsonl`, os `.log` de cada nó, os `.lua` e os [YAML dos nós](#yaml-dos-nós-config) usados (o do CarNode, o `sbg_mock.yaml` e os demais) e o bag. Num run do `sim.launch.py`, os logs ficam em `ros_log/` e cada `<nó>.log` é um symlink para o dele, com as linhas prefixadas por `[<nó>-<N>] `; o PID do launch fica em `LAUNCH_PID`. A pasta do run atual fica em `runs/CURRENT`. `runs/` fica fora do git.

- Onde: `tests/rodar_simulacao.sh`; `docs/TESTE_FSDS.md` ("O que cada arquivo de log tem").

### bag

A gravação ROS 2 (`ros2 bag record`) dos tópicos de um run, em `runs/<run>/bag/`. Ocupa ~0,5 MB/s e é desligada com `--no-bag`. Os bags de referência são o `20261107_145701` (17 voltas, 12 m/s) e o `20261122_100543` (18 voltas, 5 m/s).

### replay

Tocar o bag de um run de novo, com o mesmo Cartographer, **sem o FSDS**. Serve para testar uma mudança no SLAM com os mesmos dados.

- `rodar_replay.sh`: mapeamento.
- `rodar_replay_localizacao.sh`: mapeamento com a troca da A10 v2.

A saída vai para `runs/replay_*` ou `runs/v2_<modo>_*`.

- Onde: `tests/README.md` ("Replay"), `tests/replay/README.md`.

### sim2d

Um simulador 2D leve que roda **o mesmo `Mission`** do CarNode num mundo simplificado: pista aleatória, bicicleta cinemática e percepção com ruído. Não roda o Cartographer: a pose `map` vem de um modelo (`--slam none|lc|ideal`). Serve para testar a lógica em massa, por exemplo 60 ou 200 sementes. Grava o `carNode.jsonl` e o `sim2d.jsonl` (GT, `cone_hit`, `off_track`).

- Onde: `tests/sim2d/sim2d.py`, `tests/sim2d/sim2d_memoria.py`.

### Offline (tests/offline)

Roda a **biblioteca do Cartographer sem ROS** sobre dados gravados ou sintéticos e mede o erro contra o GT. Serve para testar uma mudança no `.lua` em segundos. O algoritmo genético (`ga.py`) fica aqui.

- Onde: `tests/offline/README.md`.

### Lote (rodar_lote.sh)

O script que roda **vários mapas do FSDS em sequência**, N voltas cada (padrão: os 7 mapas, 10 voltas). Ele abre o FSDS direto na pista, encerra o run quando o referee conta N voltas e no fim monta o `voltas.csv`. Recusa a árvore do git suja, porque o lote não serviria de baseline. A saída vai para `runs/lote_<data_hora>/`.

- Onde: `tests/rodar_lote.sh`, `tests/README.md`.

### Launch files (sim.launch.py e slam.launch.py)

Desde a Fase 6 (item 3), os nós do run ao vivo sobem por `ros2 launch mapping_simulacao sim.launch.py`, que inclui o `slam.launch.py` do `mapping_slam` (Cartographer + `troca_v2`). O `rodar_simulacao.sh` continua sendo a porta de entrada: ele confere o install, cria o run, chama o launch num grupo de processos próprio (`set -m`) e faz o encerramento ordenado. Precisam do workspace compilado na raiz (`colcon build --symlink-install`). Regras do launch:

- **Nó essencial:** se a ponte, o `sbg_mock`, o `odom2d`, o `cloud_leveler`, uma TF estática, o Cartographer, o `troca_v2`, o rosbag ou o CarNode terminar, o launch inteiro encerra (`OnProcessExit` → `Shutdown`); o CarNode freia ao receber o SIGINT. O `loop_monitor` e o `viz_node` não são essenciais.
- **Encadeamento:** o que sobe depois de outro processo (a pilha depois da INS, o `Shutdown` depois do `fim_troca`) não sobe se o launch já estiver encerrando.
- **Foxy:** só APIs que existem no Foxy e no Humble; as TFs estáticas usam a forma posicional do `static_transform_publisher`.

O replay da A10 v2 também tem launch: `ros2 launch mapping_simulacao replay.launch.py bag:=<pasta do bag>` (argumentos `taxa`, `map_lua`, `run_dir`, `monitores`, `occupancy_grid`). Ele sobe a mesma pilha (`slam.launch.py`) com `use_sim_time`, espera o `V2_READY`, toca o bag com `--clock` e, quando o bag acaba, faz a consulta final e encerra. Faz o mesmo que o `rodar_replay_localizacao.sh --modo b --lua <map_lua>` e grava o run com o mesmo nome (`v2_b_<run>_<data_hora>_<lua>`). Só roda no PC: o `--clock` do `ros2 bag play` não existe no Foxy. Não encerra sobras de outros runs: rode sozinho. O modo a continua só no script.

- Onde: `src/simulacao/launch/sim.launch.py`, `src/simulacao/launch/replay.launch.py`, `src/slam/launch/slam.launch.py`, `src/slam/mapping_slam/launch_util.py`.

### YAML dos nós (config/)

Desde a Fase 6 (item 4), os valores de ajuste de cada nó (limiares, tempos, taxas, distâncias) ficam num YAML em `config/` do pacote, carregado pelos launch files e copiado para o [run](#run). O padrão no código é o mesmo valor: sem o YAML, nada muda. O que fica no código é convenção, constante física, nome de frame ou tópico e detalhe interno (prazos do protocolo da troca, telemetria).

| YAML | nó | o que tem | carregado por |
|---|---|---|---|
| `autonomous_vehicle/config/planner_sim.yaml` | CarNode | `planner.*` ([PlannerParams](#plannerparams-e-planner_simyaml)), detector de volta, congelamento, memória, reproject, controle e [watchdog](#watchdog), contrato dos cones | `sim.launch.py` (`params:=`, `--params` do script) |
| `autonomous_vehicle/config/odom2d.yaml` | odom2d | `yaw_offset_deg` | `sim.launch.py`, `replay.launch.py` |
| `autonomous_vehicle/config/cloud_leveler.yaml` | cloud_leveler | `lidar_z`, `max_range` | `sim.launch.py`, `replay.launch.py` |
| `mapping_slam/config/troca_v2.yaml` | troca_v2 | detecção da volta e da reta | `slam.launch.py` |
| `mapping_simulacao/config/sbg_mock.yaml` | sbg_mock | driver do SBG e modelo de erro | `sim.launch.py` (`sbg_params:=`) |
| `mapping_simulacao/config/fsds_bridge.yaml` | ponte do FSDS | montagem, LiDAR, percepção interna, GT | `sim.launch.py` |

- Lidos uma vez, na subida: para mudar um valor, edite o YAML e reinicie o nó (os YAML são instalados pelo colcon: com `--symlink-install`, a edição vale sem recompilar).
- Double sempre com ponto decimal (`10.0`, não `10`): o Humble recusa inteiro em parâmetro double e o nó não sobe.
- O que vem do launch passa por cima do YAML: tópicos, `use_sim_time`, `mapa`, a fiação do `troca_v2` (`modo`, `ao_vivo`, `troca_max_s`, `esperar_voltas_carnode`).
- Andam juntos: `freeze_after_laps` (CarNode), `n_laps` (`troca_v2.yaml`) e `esperar_voltas_carnode` (`sim.launch.py`), hoje os três = 3; e a altura do LiDAR, que está no `cloud_leveler.yaml`, no `fsds_bridge.yaml` e na TF estática do launch.
- Os `rodar_replay*.sh` sobem os nós do código-fonte com os mesmos YAML (`--params-file` apontando para `src/.../config/`): replay e ao vivo usam os mesmos valores.
- As constantes das bibliotecas do CarNode (`control.py`, `coneMapper.py`, `core.py`, `localMemory.py`, `pathPlanning.py`, `globalPlanning.py`) ainda ficam no código (PR separado).
- Onde: `config/` de cada pacote; `tests/unitarios/test_params_yaml.py` confere que toda chave é declarada no nó com o mesmo tipo.

### esperar_topico e fim_troca

Os dois passos de orquestração do launch, entry points do `mapping_slam`:

- **`esperar_topico`:** espera a 1ª mensagem de um tópico, com prazo. No `sim.launch.py`, o Cartographer só sobe depois da 1ª `/imu/odometry` (até 60 s; no prazo, avisa e sobe assim mesmo). Substitui o `ros2 topic echo --once`, que não existe no Foxy.
- **`fim_troca`:** se a troca para localização pura aconteceu, cria `BAG_ENDED` e espera o `FINAL_DONE` (consulta final da trajetória 0, ver [sentinelas da troca](#sentinelas-da-troca-v2_)). Roda antes do SIGINT no Cartographer e no `troca_v2`: ao fechar o viewer (dentro do launch) e no encerramento do `rodar_simulacao.sh`, inclusive no Ctrl+C. No `replay.launch.py`, `--esperar-pronto` segura o `ros2 bag play` até o `V2_READY`, e `--exigir-troca` registra ERRO se o bag acabar sem a troca ou sem o `FINAL_DONE`.

- Onde: `src/slam/mapping_slam/esperas.py`.

### resumo.tsv

Uma linha por mapa do lote: `mapa`, `run`, `voltas`, `status` e `duracao_s`. Os status são `ok`, `timeout` (passou `--timeout-volta` sem volta nova), `run_morreu`, `run_nao_subiu`, `fsds_nao_abriu` e `interrompido` (Ctrl+C).

- Onde: `runs/lote_*/resumo.tsv`, gerado pelo `rodar_lote.sh`.

### voltas.csv

A tabela com **uma linha por volta**, gerada pelo `tabela_voltas.py` a partir de runs do FSDS e do sim2d.

- **Identificação e configuração:** `run_id`, `origem`, `mapa`, `commit`, [`codigo_alterado`](#codigo_alterado), `localizacao`, `slam`, `noise_level`, `n_cones_gt`, `volta`, `modo` (EXPLORE/TRACK) e [`aggr`](#aggr-e-aggressiveness_per_lap); depois as colunas `planner_*`.
- **Resultado da volta:** `cones_volta`, `tempo_volta`, `ambiguo`, `saiu_pista`, `dnf` (corrida não terminou, só no sim2d) e [`obs_folga_min`](#folga-e-obs_folga_min).

Uma linha `parcial` guarda os cones derrubados depois da última volta.

- Onde: `tests/analysis/tabela_voltas.py`.

### codigo_alterado

O campo do `run_start` (e coluna do voltas.csv) que diz se o run rodou com mudança não commitada:

- `True`: tinha mudança não commitada, e o commit sozinho não reproduz o run;
- `False`: árvore limpa;
- vazio: não se sabe.

Vem do `MAPPING_DIRTY` que o `rodar_simulacao.sh` exporta.

- Onde: `tests/rodar_simulacao.sh`, `carNode.py` (`run_start`).

### err_map, err_map_alinhado e ate_alinhado

As métricas de pose do `loop_monitor`:

- **`err_map_m`:** distância entre a pose `map` e o GT. É a usada nos critérios de replay, pela mediana e pelo p95 por volta.
- **`err_map_alinhado_m` / `ate_alinhado_mediana_m`:** o mesmo erro depois de um alinhamento rígido (giro e translação) entre a trajetória do SLAM e a do GT. Mede a **forma** do mapa sem o giro global do frame `map`. O BASELINE pede para não usar o `err_map_alinhado(fim)`, porque oscila demais.

- Onde: `tests/monitores/loop_monitor.py` (evento `slam_status`), `tests/replay/compare_runs.py`.

### Erro lateral e longitudinal

O erro de pose decomposto em relação ao sentido do carro. O **longitudinal** carrega o atraso da medição: cresce com a velocidade, ~0,1 s. Por isso o **lateral** é a medida confiável, e a regra do projeto é comparar pelo erro lateral.

- Onde: `docs/BASELINE.md` ("Erro de pose por volta"), `CLAUDE.md`.

### RMSE do mapa

O erro médio quadrático entre os cones confirmados do mapa e os do GT, depois de um ICP em dois passos (3,0 m e depois 1,0 m) e com pareamento a 1,0 m. No T3, o critério é até 0,17 m.

- Onde: `tests/replay/refaz_mapa.py --snapshot N --live <run>`.

### Ruído entre replays

A variação entre dois replays iguais: **±0,5 m** na mediana do `err_map`. É a régua para dizer se algo melhorou ou piorou. Uma diferença menor que isso não conta.

- Onde: `docs/BASELINE.md` ("Replay (A1)"), `CLAUDE.md`.

### Baseline

1. A tag `baseline-2026-11` e o `docs/BASELINE.md`, com os números e os runs de referência do projeto.
2. O run `20261107_145701`, sem localização pura, chamado de "baseline" nas comparações da A10.
3. A [Fase 2 da Etapa 4](#fases-da-etapa-4) (10/12): os lotes que medem o planejador antes de mexer nele.

### Fase B da v1 como referência

O run `fase_b_20261107_145701_20261122_014626` é a régua do `compare_v2.py`: a A10 v2 reprova se uma volta de 4 a 17 piorar mais de 0,5 m na mediana contra ele. O `compare_runs.py` compara com o replay v2 de 07/12 (`v2_b_20261107_145701_20261207_231539_fsds_cartographer_janela25`).

---

## Logs e eventos

### Arquivos .jsonl e telemetria

Cada processo escreve `runs/<run>/<fonte>.jsonl`, uma linha JSON por evento: `{"t": ..., "src": "carNode", "ev": "lap_closed", ...}`. O `t` é o tempo de parede (epoch), ou o relógio simulado no sim2d. As fontes são `carNode`, `fsdsBridge`, `sbgMock`, `loopMonitor`, `cloudLeveler` e `sim2d`. Alguns eventos também vão para o terminal como `[EV nome] ...`.

- Onde: `src/pipeline/autonomous_vehicle/autonomous_vehicle/telemetry.py` (`Telemetry.event`, `Telemetry.periodic`; a lista `CONSOLE_EVENTS`).

### run_start e run_end

O primeiro e o último evento de cada processo:

- **`run_start` do CarNode:** guarda o tópico dos cones, os parâmetros do detector de volta, da INS e da memória, o `planner` (PlannerParams), o `commit`, o [`codigo_alterado`](#codigo_alterado) e o `mapa`.
- **`run_end` da ponte:** guarda o `doo` final, as voltas e o `doo_apos_ultima_volta`.

- Onde: `carNode.py`, `src/simulacao/mapping_simulacao/main.py`.

### frame e ctl

- **`frame`:** um por frame de cones, com modo, origem da rota (`src_path`), quantidade de cones por cor, comandos, velocidade, `xtrack`, `pm`, `po` e contadores do mapa.
- **`ctl`:** um por passo do controle do TRACK (20 Hz), com velocidade, velocidade alvo, comandos e `xtrack`.

- Onde: `Mission.step` e `Mission.control_step` no `core.py`.

### lap_closed

O carro fechou uma volta. Campos principais:

- `lap`, `lap_time` e `lap_dist`;
- `mode` (o modo no fechamento);
- `method`: `pose_largada`, pelo LapDetector em EXPLORE, ou `progresso`, pelo ProgressCounter em TRACK;
- `trigger` (`laranja` ou `pose`) e os contadores do mapa.

O CarNode também publica `True` em `/mapping/lap_closed`.

- Onde: `Mission._on_lap` no `core.py`.

### lap_check e lap_check_pose

- **`lap_check`:** estado do LapDetector a 1 Hz, para depurar o detector.
- **`lap_check_pose`:** depois da volta 1, o LapDetector continua rodando só para **comparação**. Quando ele "fecharia" uma volta, sai este evento, mas quem conta as voltas em TRACK é o ProgressCounter.

- Onde: `Mission.step` no `core.py`.

### mode_switch

A troca EXPLORE → TRACK. Campos: `frm`, `to`, `lap` (quantas voltas o carro já tinha fechado quando trocou) e `attempt`.

Exemplo: `lap=0` quer dizer que a troca saiu do `pre_lap1`, antes de cruzar a linha; `lap=1`, que saiu do build `lap1` ou de um `retry` durante a volta 2.

- Onde: `Mission.apply_build` no `core.py`.

### traj_build e seus motivos (reason)

Uma trajetória global montada com sucesso. Campos: `reason`, `attempt`, `aggr`, `build_ms`, `cones`, `midpoints`, `folga_min_m`, `n_points`, `length_m`, `v_max`, `v_min`, `kappa_max` e outros.

Os motivos (`reason`):

| reason | Quando |
|---|---|
| `pre_lap1` | Em EXPLORE, chegando na linha da volta 1 (portão à frente ou perto da largada). O carro já entra em TRACK para cruzar o portão pela trajetória global |
| `lap1` | Ao fechar a volta 1 |
| `lapN` (`lap2`, `lap3`, ...) | Ao fechar a volta N em TRACK, com a agressividade maior |
| `retry` | Depois da volta 1, ainda em EXPLORE (os builds anteriores falharam), nova tentativa a cada 2 s |
| `loop_closure` | Em TRACK, depois de um [reproject](#reproject) que mudou o mapa |

Desde 08/12, uma volta seguida de reproject gera um único `traj_build` (`lapN`), e não mais `lapN` + `loop_closure`. Variações do evento: `traj_build_descartado` (o mapa ou a volta mudaram durante o cálculo), `traj_build_erro` (exceção) e `traj_build_sem_reproject`.

- Onde: `Mission.apply_build` no `core.py`; `CarNode._build_worker` no `carNode.py`.

### traj_build_fail

A trajetória não saiu, e o carro fica com a anterior ou continua em EXPLORE. O campo `fail` diz o motivo: `poucos_midpoints` (menos de 4), `laco_nao_fechou` ou `folga_baixa` (folga abaixo de 0,9 m).

- Onde: `GlobalPlanner.buildTrajectory` no `globalPlanning.py`.

### map_frozen, map_reprojected e map_snapshot

- **`map_frozen`:** o mapa de cones congelou (`reason`, por exemplo `lap3`, e `lap`).
- **`map_reprojected`:** um [reproject](#reproject) terminou. Campos: `motivo` (`movimento`, `volta_1..3`, `pos_congelamento`), `max_move_m`, `duracao_ms`, `frozen_at_lap` e contadores.
- **`map_snapshot`:** o mapa completo ao fechar cada volta. É o que o `refaz_mapa.py --snapshot N` mede.

- Onde: `core.py` (`_freeze_map`, `_on_lap`), `carNode.py` (`_reproject`).

### lap_summary

Um por volta do **referee**, no `fsdsBridge.jsonl`. Campos: `lap`, `lap_time` (s), `doo_lap`, `doo_total`, `fonte` e `ambiguo`. O sim2d grava o mesmo evento. O `rodar_lote.sh` conta esses eventos para saber quando parar.

- Onde: `src/simulacao/mapping_simulacao/lap_summary.py`.

### slam_status, loop_closure e map_odom_jump

Os eventos do `loop_monitor`, gravados no `loopMonitor.jsonl`:

- **`slam_status` (1 Hz):** nós, restrições intra e inter, `map->odom`, erro da pose map e odom contra o GT e o erro alinhado.
- **`loop_closure`:** cada aumento das restrições inter.
- **`map_odom_jump`:** salto da TF `map->odom` acima de `JUMP_M` = 0,05 m ou `JUMP_DEG` = 0,5° entre duas leituras. O `compare_runs.py` só conta os saltos acima de 1 m ("jumps>1m").

- Onde: `tests/monitores/loop_monitor.py`.

### cones_contrato

A saúde da entrada de cones, a cada 5 s e no fim do run (`final: true`): mensagens, vazias, descartes por valor não finito ou cor inválida, e a **idade** do carimbo (chegada − captura; acima de 0,5 s gera aviso).

- Onde: `CarNode._contrato_emit` no `carNode.py`; `docs/INTERFACES.md`.

### Sentinelas da troca (V2_*)

São arquivos vazios ou com uma mensagem, na pasta do run, que o `troca_v2.py` e o `rodar_simulacao.sh` usam para se avisar:

- `V2_SWITCH_DONE`: a troca terminou;
- `V2_ABORTADA`: abortou antes do finish e segue mapeando;
- `V2_ERROR`: falhou depois do finish, e o vigia freia o carro;
- `V2_AVISO`: aviso não fatal;
- `BAG_ENDED` (criado pelo script no encerramento) e `FINAL_DONE` (o `troca_v2.py` responde depois da consulta final da trajetória 0).

Os eventos detalhados ficam em `eventos_v2.jsonl`.

- Onde: `src/slam/mapping_slam/troca_v2.py`; `vigia_a10` no `tests/rodar_simulacao.sh`.
