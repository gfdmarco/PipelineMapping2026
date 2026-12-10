---
name: "ros2-mapeamento"
description: Convenções e contratos do código do Mapeamento da Unicamp E-Racing Driverless (repo mapping_cartographer) — frames e eixos, tópicos, árvore de TFs, carimbos de tempo, Foxy na Jetson vs Humble no PC, FSDS, Cartographer e regras de trabalho. Use sempre que for ler, escrever, revisar ou depurar código ROS2 do Mapeamento ou da interface com Percepção/Controle; em conflito com a skill genérica ros2, esta tem prioridade.
---

# ROS2 no Mapeamento (Unicamp E-Racing Driverless)

Estas são as convenções da equipe. As skills genéricas (`ros2`, `robotics-testing`, `docker-ros2-development`, `robot-bringup`) dão boas práticas gerais; **quando divergirem, vale o que está aqui**. Os valores abaixo foram registrados em conversas até dez/2026: se o código atual disser outra coisa, **o código vence** — confira antes de afirmar e avise o usuário da divergência.

## Regras de trabalho

- **Repositório oficial: `mapping_cartographer`** (GitHub `gfdmarco/mapping_cartographer`, desde a Etapa 6). O simulador, a biblioteca `fsds`, o `settings.json` e o modelo YOLO ficam no `mapping_engine`, ao lado (ou em `MAPPING_ENGINE_DIR`). O antigo `Mapping2026` fica só como arquivo: não se trabalha nele.
- Estrutura: `src/pipeline/autonomous_vehicle/` (pacote do carro), `src/slam/` (pacote `mapping_slam`: código em `src/slam/mapping_slam/` — `troca_v2.py`, `fase_b_start.py`, `pose_util.py`, `svc_util_mt.py`, `rcl_timeout_util.py`; os 3 `.lua` continuam em `src/slam/config/`), `src/simulacao/` (pacote `mapping_simulacao`: código em `src/simulacao/mapping_simulacao/` — `main.py`, `sbg_mock.py`, `sbg_model.py`, `lap_summary.py`; parâmetros em `src/simulacao/config/sbg_mock.yaml`), `tests/` (scripts `rodar_*.sh`, `monitores/`, `replay/`, `analysis/`, `offline/`, `sim2d/`, `unitarios/`), `docs/` e `runs/` (fora do git). Nenhum caminho fixo: a raiz sai de `.mapping_root` ou `MAPPING_ROOT`.
- Pacotes (Fase 6, item 2): 3 pacotes `ament_python` (`autonomous_vehicle`, `mapping_slam`, `mapping_simulacao`), que compilam no Foxy e no Humble. `telemetry.py` e `ground_filter.py` existem só no `autonomous_vehicle` (a simulação depende dele, nunca o contrário). Launch files (Fase 6, item 3): o `tests/rodar_simulacao.sh` chama `ros2 launch mapping_simulacao sim.launch.py` (que inclui o `slam.launch.py` do `mapping_slam`) e exige o workspace compilado na raiz (`colcon build --symlink-install`); nó essencial que termina encerra o launch; só APIs de launch que existem no Foxy (TF estática na forma posicional, sem `ros2 topic echo --once` nem `ros2 bag play --clock`). Os `tests/rodar_replay*.sh` ainda sobem do código-fonte, com `PYTHONPATH` + `python3 -c "from <módulo> import main; main()"`.
- **Forma de trabalho: branch `feat/...` ou `fix/...` → commits → PR → revisão → `main`.** A edição é feita direto na branch e revisada no PR, sem cópia, `.patch` ou `.bak`. Nada direto na `main`.
- **Nunca alterar arquivos na máquina do usuário sem ele pedir.** Sugira a mudança; aplique só com o ok dele. `git push`, `sudo` e instalação ficam com o usuário.
- Toda mudança de comportamento precisa de validação: run no FSDS (o `tests/rodar_simulacao.sh` grava o bag em `runs/<data_hora>/bag`) e/ou replay (`tests/rodar_replay.sh`, `tests/rodar_replay_localizacao.sh`). Diga como validar, não só o que mudar.

## Ambientes

- **PC (simulação):** ROS2 Humble + FSDS. Instalação pelo `instalar.sh` do `mapping_engine`. A imagem Docker (ros:humble + cartographer-ros + ultralytics) ficou como referência para 2027.
- **Carro:** Jetson AGX Xavier com **ROS2 Foxy**. As skills genéricas foram escritas para Humble+: antes de usar uma API, flag ou formato (ex.: armazenamento de bag, APIs de parâmetros, launch), **confirme que existe no Foxy**. Compilar nativamente na Jetson (ARM64), modo de 30 W (`sudo nvpmodel -m 0 && sudo jetson_clocks`) e validar tempo real lá — o Cartographer roda só em CPU.
- A integração no carro real (driver do SBG 3.1+, launch do carro, isolar a atuação do FSDS) ficou para 2027.

## Eixos e frames — a maior fonte de bugs da equipe

- **Mundo:** REP-103 (x, y, z com y à esquerda; ENU).
- **Contrato dos cones (ata de 12/11, decisão tomada):** `geometry_msgs/PoseArray`, `header.stamp` = instante da captura, `header.frame_id` = `base_link` no FSDS e `zed_link` no carro (proposto à Percepção em 08/12: origem na lente esquerda da ZED, com os eixos deste contrato, não o óptico; o CarNode converte pela TF estática), **x = frente, y = ESQUERDA, z = cor** (0 azul, 1 amarelo, 2 laranja grande; 3 laranja pequeno só no FSDS). Vetor vazio quando não há cones. QoS `qos_profile_sensor_data` (best_effort, volatile). Tópico no carro: `/lidar_node/final_array`; no FSDS: `/lidar_node/cones`.
- **Percepção em 08/12:** posições medidas a partir da ZED (falta medir até o `base_link`); azul = 0 no modelo; hoje só saem as cores 0 e 1. O `frame_id` do contrato é `zed_link` (08/12). Pendente: a Percepção passar a publicar com esse nome; hoje ela acha que sai `laser_link`. Em aberto: o laranja = 2. O LiDAR real tem x à direita e y à frente: não aplique a TF dele a cones que já vêm com x à frente. Contrato em `docs/INTERFACES.md` (aplicado no CarNode pelo PR #3). Alcance de ~7 m, 10 Hz. O `perception.zip` tem código de 04/11, anterior à ata: nele o `final_array` ainda é `Float32MultiArray`; a troca de tipo no mesmo tópico precisa ser feita junto.
- **Formato antigo** (`Float32MultiArray`, `cones_msg:=array`): `[lateral (+DIREITA), frente, classe]`, sem carimbo. Removido do CarNode na Fase 6 (com o `use_internal_perception`): o `PoseArray` é o único caminho.
- Convenção interna do PathPlanner: lateral positiva = direita. `/teste/route` (Controle, `PoseStamped`): x = frente, y = −lateral (REP-103).
- **`frames.py` é a fonte única das convenções de eixos.** Conversões carro↔mundo devem usar as funções de lá (ou `carToWorld`/`worldToCar`), nunca rotação escrita à mão — trocas de eixo/sinal já apareceram no `coneMapper.globalizer`, no `globalPlanning.localWindow` e no layout do `final_array`.
- Ao revisar qualquer conversão, escreva explicitamente "entra em [frame/ordem/sinal], sai em [frame/ordem/sinal]".

## Árvore de TFs e tempo

- `map → odom` (Cartographer) → `base_link` (driver do SBG; na simulação o `sbg_mock` faz esse papel). Estáticas: `base_link → lidar_link`, `base_link → imu_link`.
- O driver do SBG usa `initFrameId: "utm"` (não `"map"`), para não brigar com o `map → odom` do Cartographer.
- **Consulte a TF no carimbo da medição, não em "agora".** Os cones são posicionados com a pose do instante de captura; usar a pose atual piorou muito o mapa (RMSE 0,32 → 0,10 m ao corrigir).

## Tópicos e nós principais

- `/imu/odometry` → `odom2d` → `/mapping/odom_2d` (só yaw, z = 0; `yaw_offset_deg` = +0,801° corrige a convergência UTM em Campinas).
- Nuvem crua do LiDAR → `cloud_leveler` → `/mapping/points_level` (nivela pelo plano do chão).
- Cartographer: `odom:=/mapping/odom_2d`, `points2:=/mapping/points_level`. Sobe só depois que a INS alinha.
- CarNode: lê os cones, mantém o `ConeMapper` e a missão; publica `/mapping/lap_closed`.

## Cartographer e missão — não mexer sem validar

- 2D, **IMU desligada** (a gravidade estimada pelo acelerômetro inclina nas curvas). `constraint_builder.min_score` = 0,80 (contra falsos fechamentos de laço pelo espaçamento ~4 m dos cones). Pesos do `.lua` vieram de algoritmo genético: qualquer mudança passa pelo replay offline (`tests/offline/`: `carto_offline`, `eval.py`, `ga.py`, `val.py`).
- **Localização pura (A10 v2, feita em 07/12):** padrão do `tests/rodar_simulacao.sh` desde 10/12; a opção de linha de comando antiga não existe mais (dá erro). Depois da 3ª volta, troca sozinho para localização (modo b, `linear_search_window` = 2,5 m). Código em `src/slam/mapping_slam/troca_v2.py` e números no `docs/BASELINE.md`. Ruído de localização entre replays iguais: ±0,5 m; compare pelo erro lateral, porque o longitudinal carrega o atraso da medição. O mapa é outra régua: RMSE de 0,065 a 0,204 m em 11 runs da `main` (10/12).
- Missão EXPLORE → TRACK (`core.py`). Mapa congela ao **fechar a 3ª volta** (`freeze_after_laps=3`); o reproject continua só com as detecções das voltas 1–3, e é forçado ao fechar cada uma delas e 10 s depois do congelamento (sem isso, sobram cones duplicados). Cor dos cones corrigida pelo lado em relação à trajetória.
- **Rota local com memória** (`localMemory.py`, 08/12): cones dos últimos 5 s até 12 m, no frame `odom`, projetados para a pose atual. Desligar: `local_memory_s:=0.0` (o Humble rejeita o inteiro 0).
- Pistas do FSDS: TrainingMap (a de sempre) e CompetitionMap1 (mais difícil). Mudança no EXPLORE se valida nas duas.

## Threads e locks do CarNode

- `self.lock` protege mapa, trajetória e missão, e o controle a 20 Hz espera por ele: só trocas rápidas lá dentro. Padrão: **copiar com lock, calcular sem lock, trocar com lock**.
- `slam_lock` serializa `_on_trajectory` e `_build_worker`. Ordem: `slam_lock` antes do `self.lock`; o controle nunca pega o `slam_lock`.
- O `done_callback` de um serviço roda como tarefa avulsa do executor, **fora de qualquer callback group** (Foxy e Humble).

## Armadilhas já vistas (checar em revisões)

- Nome diferente entre `declare_parameter` e `get_parameter`.
- Callback pesado bloqueando o executor (ex.: `ENABLE_PLOT=True` com matplotlib derrubou `/teste/route` para ~2,8 Hz na Jetson); trabalho lento vai para outro callback group / `MultiThreadedExecutor`.
- Retornos `None` sem guarda (ex.: trajetória que não fecha o laço).
- Processos `cartographer_node` sobrando de runs anteriores.
- QoS incompatível entre Percepção e Mapeamento: uma assinatura `reliable` não recebe nada de um publicador `best_effort`. O contrário funciona, por isso o lado que assina usa `best_effort`.