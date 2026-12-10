# mapping_cartographer

Mapeamento da Unicamp E-Racing, divisão Driverless. O carro monta o mapa dos cones da pista na primeira volta, calcula uma trajetória global e passa a segui-la. A localização vem do Cartographer 2D (LiDAR + odometria da INS), que passa sozinho para [localização pura](docs/GLOSSARIO.md#localização-pura) depois da 3ª volta. Se essa troca abortar antes de terminar, ele continua mapeando até o fim.

Hoje tudo roda no simulador **FSDS**, com uma INS simulada (`sbg_mock.py`) que publica os mesmos tópicos e TFs do driver do SBG Ellipse2-D do carro. A integração no carro real fica para 2027.

O simulador, a biblioteca `fsds`, o `settings.json` e o modelo YOLO ficam no repositório irmão [mapping_engine](https://github.com/gfdmarco/mapping_engine).

Chegou agora? Os termos e siglas do projeto (EXPLORE/TRACK, A10, modo b, reproject, aggr, doo...) estão no [glossário](docs/GLOSSARIO.md).

<!-- Imagem ou GIF do map_viewer durante um run. Quando existir, salve em docs/img/ e troque este comentário por:
![map_viewer durante um run](docs/img/map_viewer.gif)
-->

## Resultados

Todos os números são do [`docs/BASELINE.md`](docs/BASELINE.md). Cada linha é **um run individual no FSDS**, ao vivo, e não uma média. O BASELINE traz o contexto completo de cada um.

### Localização: sem e com a troca para localização pura

| Run | Pista | Condição | Voltas | Erro de pose nas voltas 13 a 17 (mediana por volta, [alinhado](docs/GLOSSARIO.md#err_map-err_map_alinhado-e-ate_alinhado)) | [Fila máxima do SLAM global](docs/GLOSSARIO.md#fila-do-slam-global) | Cones derrubados ([referee](docs/GLOSSARIO.md#referee)) |
|---|---|---|---|---|---|---|
| `20261107_145701` | TrainingMap | sem localização pura | 17 (+ volta 18) | 18–25 m (degrada a partir da volta 11) | 2660 | 110 nas 17 voltas |
| `20261207_224554` | TrainingMap | `--localizacao` (troca automática depois da volta 3) | 17 | 0,38–0,66 m | 2 (da volta 4 à 17) | 18 nas 17 voltas |

O run `20261107_145701` teve 115 cones derrubados no total, contando a volta 18.

### Mapa de cones

[RMSE](docs/GLOSSARIO.md#rmse-do-mapa) do último [`map_snapshot`](docs/GLOSSARIO.md#map_frozen-map_reprojected-e-map_snapshot) de cada run, medido com `tests/replay/refaz_mapa.py --snapshot N --live <run>`. Conta só os [cones confirmados](docs/GLOSSARIO.md#cones-confirmados-e-tentativos), com ICP em dois passos (3,0 m e depois 1,0 m) e pareamento a 1,0 m.

| Run | Pista | Condição | Voltas | Cones do GT no mapa | Duplicados | Cones sem par no GT | RMSE | Derrubados (referee) |
|---|---|---|---|---|---|---|---|---|
| `20261107_145701` | TrainingMap | sem localização pura | 17 (+ volta 18) | 196 de 196 | 0 | 2 | 0,083 m | 115 no run |
| `20261207_224554` | TrainingMap | `--localizacao` | 17 | 196 de 196 | 10 | 1 | 0,361 m | 18 |
| `20261208_141655` | CompetitionMap1 | `--localizacao`, memória de cones | 5 | 174 de 174 | 0 | – | 0,083 m | 8 |
| `20261208_142237` | TrainingMap | `--localizacao`, memória de cones | 6 | 196 confirmados | 0 | – | 0,108 m | 4 |

Os duplicados do `20261207_224554` foram corrigidos em 08/12 (commit `5812828`, reproject forçado nas voltas 1 a 3 e depois do congelamento). Os 6 runs de 08/12 com a correção tiveram 0 duplicados.

Para comparar: no run `20261208_133029` (CompetitionMap1, 2 voltas, sem a memória de cones), o mapa ficou com 118 de 174 cones e RMSE de 0,362 m, e 27 cones foram derrubados.

## Fluxo

```mermaid
flowchart LR
    FSDS["FSDS<br/>(mapping_engine)"]
    BRIDGE["mapping_simulacao/main.py<br/>ponte: LiDAR, YOLO, referee"]
    SBG["mapping_simulacao/sbg_mock.py<br/>INS simulada"]
    LEV["cloud_leveler"]
    O2D["odom2d"]
    CARTO["Cartographer 2D"]
    TROCA["troca_v2.py<br/>(troca para localização pura)"]
    CAR["CarNode<br/>mapa de cones, missão,<br/>planejamento, controle"]
    MON["loop_monitor, viz_node,<br/>map_viewer"]
    RUNS[("runs/&lt;data_hora&gt;<br/>jsonl, logs, bag")]

    FSDS --> BRIDGE
    FSDS --> SBG
    BRIDGE -- "fsdsLidar3D" --> LEV
    BRIDGE -- "/lidar_node/cones" --> CAR
    SBG -- "/imu/odometry" --> O2D
    SBG -- "TF odom→base_link" --> CAR
    LEV -- "/mapping/points_level" --> TROCA
    O2D -- "/mapping/odom_2d" --> TROCA
    TROCA -- "/v2/points_level, /v2/odom_2d" --> CARTO
    CARTO -- "TF map→odom" --> CAR
    CAR -- "setCarControls" --> FSDS
    CARTO --> MON
    CAR --> MON
    MON --> RUNS
    CAR --> RUNS
```

O Cartographer recebe a nuvem e a odometria pelo `troca_v2.py`, que segura os dados durante a troca para localização pura. Até a 10/12 isso dependia da opção `--localizacao`; agora é o padrão (por isso os runs antigos das tabelas acima ainda citam a opção).

## Início rápido

Requisitos: Ubuntu 22.04, ROS 2 Humble e GPU NVIDIA. O `instalar.sh` do `mapping_engine` confere e instala o resto.

```bash
# 1. Os dois repositórios lado a lado
git clone https://github.com/gfdmarco/mapping_cartographer.git
git clone https://github.com/gfdmarco/mapping_engine.git

# 2. Dependências e simulador
cd mapping_engine && ./instalar.sh

# 3. Abrir o FSDS, escolher a pista e ESPERAR ela carregar
./abrir_fsds.sh

# 4. Em outro terminal, com a pista já carregada
cd ../mapping_cartographer/tests && ./rodar_simulacao.sh
```

Para encerrar, feche a janela do map_viewer e **só depois** feche o FSDS. Opções, replay, análise e erros comuns estão em [`tests/README.md`](tests/README.md).

## Pastas

```
mapping_cartographer/
├── src/
│   ├── pipeline/autonomous_vehicle/   pacote ROS 2 do carro: CarNode, mapa de cones, missão,
│   │                                  planejamento, controle, odom2d, cloud_leveler
│   ├── slam/                          pacote ROS 2 mapping_slam: os 3 .lua do Cartographer (config/)
│   │                                  e a troca automática para localização pura, A10 v2 (mapping_slam/)
│   └── simulacao/                     pacote ROS 2 mapping_simulacao: ponte com o FSDS e INS
│                                      simulada (sbg_mock); usa telemetry e ground_filter do autonomous_vehicle
├── tests/
│   ├── rodar_simulacao.sh             run ao vivo no FSDS
│   ├── rodar_replay.sh                replay de um bag, sem FSDS
│   ├── rodar_replay_localizacao.sh    replay com a troca para localização pura
│   ├── monitores/                     loop_monitor, map_viewer, viz_node, diag_check
│   ├── replay/                        ferramentas de replay e comparação
│   ├── analysis/                      métricas e dashboard de um run
│   ├── offline/                       Cartographer sem ROS, para testar o .lua
│   ├── sim2d/                         simulador 2D para testes em massa da lógica
│   └── unitarios/                     testes offline do CarNode
├── docs/                              BASELINE, INTERFACES, TESTE_FSDS e registros
└── runs/                              saída dos runs (fora do git)
```

O arquivo vazio `.mapping_root` marca a raiz: os scripts acham as pastas a partir dele ou da variável `MAPPING_ROOT`.

## `MAPPING_ENGINE_DIR`

Os scripts procuram o `mapping_engine` em `../mapping_engine`, ao lado desta pasta. Se ele estiver em outro lugar:

```bash
MAPPING_ENGINE_DIR=/caminho/do/mapping_engine ./rodar_simulacao.sh
```

Sem ele, o `rodar_simulacao.sh` para logo no início com `ERRO: .../fsds_python/fsds nao encontrado`.

## Como contribuir

1. Crie uma branch `feat/...` (ou `fix/...`) a partir da `main`.
2. Faça commits pequenos, com mensagens que digam o que mudou.
3. Abra um PR. Ele entra na `main` depois da revisão. Nada vai direto para a `main`.

Toda mudança de comportamento precisa de validação: um run no FSDS, um replay ou os dois. Diga no PR qual foi e quais números mudaram. Mudanças no `.lua` passam antes pelo `tests/offline/`. Mudanças no EXPLORE se validam nas duas pistas (TrainingMap e CompetitionMap1). As convenções de eixos, TFs e tópicos estão em [`docs/INTERFACES.md`](docs/INTERFACES.md) e em [`CLAUDE.md`](CLAUDE.md).

## Créditos

- **Gabriel de Marco:** Mapeamento, autor principal.
- **Felipe Capovilla:** código inicial que deu origem ao projeto.
- **Arthur Morita:** Mapeamento.
- **Unicamp E-Racing**, divisão Driverless.

## Licença

[AGPL-3.0](LICENSE).

As skills `ros2`, `robotics-testing`, `docker-ros2-development` e `robot-bringup` em `.claude/skills/` são de terceiros, sob **Apache-2.0**: foram copiadas sem alteração de [arpitg1304/robotics-agent-skills](https://github.com/arpitg1304/robotics-agent-skills) (commit `8a39029`). O `LICENSE` e o `NOTICE` de cada uma ficam na pasta dela. O FSDS e a biblioteca `fsds` estão no `mapping_engine`, com as próprias licenças.
