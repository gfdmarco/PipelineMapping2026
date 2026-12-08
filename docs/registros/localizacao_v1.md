> **Nota (Etapa 6, migração de 08/12/2026):** este registro é anterior à migração e não foi reescrito. Os caminhos citados são os do `Mapping2026`. Correspondência com o `mapping_cartographer`:
>
> | Antes | Agora |
> |---|---|
> | `Tests/Tests/replay/replay.sh` | `tests/rodar_replay.sh` |
> | `replay/localizacao_v2/troca_v2.py`; `replay/localizacao/fase_b_start.py` | `src/slam/localizacao/` |
> | `.lua` (`SLAM/SLAM/.../first_slam/config`, `replay/localizacao`, `replay/localizacao_v2`) | `src/slam/config/` |
> | scripts `.py` de `Tests/Tests/replay/` e das subpastas `duplicados/`, `memoria_cones/`, `localizacao/`, `localizacao_v2/` | `tests/replay/` |
> | `~/Mapping2026/runs/` | `runs/` |
> | `*.patch`, `*_novo.py`, `carNode_orig.py`, `fase_a.sh`, `fase_b.sh`, `lap3_cutover.py`, `dedup_relay.py`, `compare_fase_b.py`, `regressao_bag.py` | não migraram (continuam no `Mapping2026`) |

# A10 v1 — localização pura do Cartographer depois da volta 3 (duas fases)

Isola a **localização pura**: mapeia normalmente até o fim da volta 3, congela
esse mapa (`.pbstream`, `pure_localization_trimmer`), e testa se o Cartographer
se localiza dali até o fim (voltas 4-17) **sem mais construir mapa**, a partir de
uma pose inicial exata. Usa o replay de `Tests/Tests/replay/` como base — nada ali
(`replay.sh`, `qos_overrides.yaml`, `compare_runs.py`, `odom_tf_replay.py`) é
alterado, nem o `fsds_cartographer.lua` original.

## Por que duas fases e os detalhes de tempo/pose importam

- **`fsds_cartographer_localization.lua`** é uma CÓPIA completa do original (não
  um `include` — o `cartographer_node` só aceita um diretório extra de busca além
  da instalação do Cartographer), com `TRAJECTORY_BUILDER.pure_localization_trimmer
  = {max_submaps_to_keep = 3}` e `publish_tracked_pose = true` acrescentados.
- **Pausa exata na volta 3 (Fase A)**: `lap3_cutover.py` detecta o fim da volta 3
  pela pose de ground truth, pausa o `ros2 bag play` (`/rosbag2_player/pause`) ANTES
  de qualquer serviço do Cartographer, e só então faz `finish_trajectory` →
  `trajectory_query` (pose) → `write_state` → calcula `T3`. Assim pose, mapa salvo
  e `T3` vêm do mesmo instante congelado.
- **Pose inicial exata (Fase B)**: o `/start_trajectory` do `cartographer_ros` tem
  um detalhe não documentado — o campo `initial_pose` do request é relativo à pose
  do **primeiro nó** da trajetória 0 (`relative_to_trajectory_id`), não ao frame
  `map` direto, por causa de um timestamp interno sempre zerado
  (`cartographer_ros/node.cpp:581-620` + `pose_graph_2d.cc:1050-1129`). Por isso
  `fase_b_start.py` consulta essa pose-âncora via `/trajectory_query` (a trajetória
  0 está congelada — `-load_frozen_state=true` — então essa pose-âncora é fixa) e
  compõe `relative_pose = inverse(ancora) * pose_desejada` antes de chamar
  `/start_trajectory`. Sem essa composição, a pose inicial sairia deslocada pela
  posição do PRIMEIRO ponto da volta 1, não pelo fim da volta 3.
- **`T3` em tempo de gravação do bag**: `/rosbag2_player`'s `--start-offset` conta
  em tempo de gravação (o `/clock` do bag), não no relógio de parede do replay —
  por isso o `T3` vem do clock sim no instante exato da pausa (`self.get_clock().
  now()`, não uma assinatura de `/clock`: o `ros2 bag play` publica `/clock`
  best-effort, e uma assinatura `reliable` — o default do rclpy — nunca recebe
  nada), não do `header.stamp` da mensagem de GT que disparou o cruzamento.
- **`/tf_static` com `--start-offset` (Fase B)**: o bag só tem `/tf_static`
  gravado UMA vez, no início (latched/`transient_local`). Com `--start-offset T3`
  o `ros2 bag play` pula isso, e o Cartographer nunca recebe
  `base_link->lidar_link`/`imu_link` e descarta a trajetória inteira. Por isso
  `fase_b.sh` sobe `static_tf_replay.py`, que lê `/tf_static` do **arquivo do bag
  inteiro** (via `rosbag2_py`, sem depender do `--start-offset`) e republica com
  um `StaticTransformBroadcaster` que fica vivo durante toda a Fase B. Antes de
  despausar, `fase_b_start.py` confirma por TF que essas duas transformações
  existem (confirmei pela QoS do `metadata.yaml` que `/tf_static` é o único
  tópico `transient_local` do bag — nenhum outro tópico tem esse problema).
- **Mensagem duplicada no resume do bag (Fase B)**: na transição
  `--start-offset` (pausado) → `/rosbag2_player/resume`, o `ros2 bag play` pode
  publicar duas vezes a mensagem mais próxima do ponto de corte `T3` (confirmado
  lendo o bag `20261122_100543` inteiro direto do arquivo via `rosbag2_py`: sem
  nenhuma duplicata gravada — ela nasce em tempo real, no replay). O Cartographer
  aborta com `Check failed: data.time > ...->first` nesse caso. `dedup_relay.py`
  fica entre `/mapping/odom_2d`/`/imu/data`/`/mapping/points_level` e o
  Cartographer (remapeado para `/localizacao/odom_2d`/`/localizacao/imu`/
  `/localizacao/points_level`), descartando qualquer mensagem com `header.stamp`
  menor ou igual ao último repassado. `odom2d.py`/`cloud_leveler.py` não são
  alterados — continuam publicando em `/mapping/*` como sempre; só o que o
  Cartographer assina na Fase B passa pelos relays. `fase_b_start.py` confirma
  que os três tópicos `/localizacao/*` têm publicador e assinante antes do
  `/start_trajectory`.
- Toda espera de serviço/condição (serviço aparecer, clock sim chegar em `T3`,
  TF estática existir, dedup relays com publicador/assinante) tem timeout de
  20 s com mensagem dizendo qual passo falhou — se travar, o terminal vai dizer
  onde. A saída de `fase_b_start.py` também vai para `fase_b_start.log` na
  pasta do run (antes só aparecia no
  terminal).

## Passo 1 — Fase A

```bash
cd ~/Mapping2026/Tests/Tests/replay/localizacao
./fase_a.sh
```

Cria `~/Mapping2026/runs/fase_a_20261107_145701_<ts>/` com `mapa_fase_a.pbstream`,
`pose_fim_volta3.yaml` (`pose_trajectory_query` — a que a Fase B usa — e
`pose_tf_lookup`, só para comparação; a diferença entre as duas vem anotada no
próprio arquivo), `t3_offset.txt` e `loopMonitor.jsonl` (voltas 1-3). Se o
`lap3_cutover.py` estourar algum timeout, o script imprime "FASE A FALHOU: ..."
com a causa (ver também `lap3_cutover.log` nessa pasta).

### Checagem da Fase A antes de ir para a Fase B

A referência para as duas comparações (esta e a do passo 3) é o **replay**
`~/Mapping2026/runs/replay_20261107_145701_20261121_203941` — não o run ao vivo
`20261107_145701` (esse continua sendo só a fonte do bag para `fase_a.sh`/`fase_b.sh`).

```bash
python3 ../compare_runs.py ~/Mapping2026/runs/replay_20261107_145701_20261121_203941 \
    ~/Mapping2026/runs/fase_a_20261107_145701_<ts>
```

As voltas 1-3 devem bater dentro de **±0,5 m** de ruído entre si (`err_map_m`
mediana/p95) com esse replay de referência — os dois mapeiam igual até aí. Se
divergir mais que isso, o problema está no mapeamento/congelamento (ANTES da
Fase B); vale resolver isso primeiro se a Fase B também saír errada.

## Passo 2 — Fase B

```bash
./fase_b.sh ~/Mapping2026/runs/fase_a_20261107_145701_<ts>
```

(segundo argumento opcional para usar outro bag; default é o bag original). Cria
`~/Mapping2026/runs/fase_b_20261107_145701_<ts>/` com `loopMonitor.jsonl`
(voltas 4-17), `tracked_pose/` (bag só com `/tracked_pose`) e os `.log` de cada nó.
Se `fase_b_start.py` falhar (timeout em algum passo), o script imprime o erro e
sai — nesse caso o bag fica pausado e os nós sobem; `Ctrl+C` encerra tudo.

Abra o RViz se quiser acompanhar (mesmo `fsds_replay.rviz` do replay normal, já
tem `/map`):
```bash
rviz2 -d ~/Mapping2026/Tests/Tests/replay/fsds_replay.rviz --ros-args -p use_sim_time:=true
```

## Passo 3 — comparar com o replay de referência (voltas 4-17)

```bash
python3 compare_fase_b.py ~/Mapping2026/runs/replay_20261107_145701_20261121_203941 \
    ~/Mapping2026/runs/fase_b_20261107_145701_<ts>
```

Imprime a tabela por volta (4 a 17), lado a lado — referência vs. Fase B:
`err_map_m` mediana/p95, `err_map_alinhado_m`/`ate_alinhado_mediana_m` finais,
`map_odom_jump` com `dxy>1m`, `loop_closure`.

**Critério nas voltas 13-17**: nesse replay de referência, o `err_map_m` mediana
sobe para algo entre **6 e 49 m** nessas voltas (o mapa degrada com a otimização
contínua). O que se espera da Fase B (localização pura, mapa congelado) é
`err_map_m` mediana **perto de 1 a 1,5 m** nas voltas 13-17 — bem menor que a
referência. Se a Fase B sair parecida com a referência (também subindo para a
faixa de 6-49 m), isso significa que a **localização pura NÃO ajudou**: o
problema não está em continuar otimizando o mapa, está em outro lugar (ex.: a
nuvem/odometria degradando igual, ou a pose inicial/mapa congelado já carregando
o mesmo erro).

No final, imprime também `err_map_m` (mediana e máximo) dos primeiros 10 s de
`loopMonitor.jsonl` da Fase B (a partir de quando o bag é despausado — antes
disso não há TF/GT novos para comparar). Esperado **< 1 m**; se vier maior, o
problema é na pose inicial (reveja `pose_fim_volta3.yaml` e os logs de
`fase_b_start.py`/`cartographer.log` da Fase B).

## Não roda nada automaticamente

Não executo `fase_a.sh`, `fase_b.sh`, o RViz nem `compare_fase_b.py` — os comandos
acima são para você rodar nos seus terminais.
