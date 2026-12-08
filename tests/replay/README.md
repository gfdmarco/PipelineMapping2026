# Replay offline do run `20261107_145701` (sem FSDS)

Reproduz o run gravado por `rodar_simulacao.sh` em `runs/20261107_145701` tocando
o bag, sem precisar do FSDS aberto, usando o mesmo `cartographer_node` do run ao vivo.

## Por que precisa de `odom_tf_replay.py`

O bag não tem `/tf` de propósito (comentário junto do `BAG_TOPICS` em `tests/rodar_simulacao.sh`: no replay o
Cartographer publica `map->odom` de novo, e o `/tf` gravado brigaria com ele). No run
ao vivo, a TF `odom->base_link` vinha do `sbg_mock.py`, que fala direto com a API do
FSDS — não lê nenhum tópico ROS como entrada. Por isso essa TF não pode ser "tocada"
do bag: ela é **reconstruída**, mensagem a mensagem, a partir de `/imu/odometry` (a
pose publicada ali já é idêntica à pose que o sbg_mock usava para montar a TF).

`/mapping/points_level` e `/mapping/odom_2d` gravados no bag **não são tocados**: o
`cloud_leveler.py` e o `odom2d.py` rodam de novo em cima dos tópicos crus
(`fsdsLidar3D`, `/imu/odometry`), exatamente como no run ao vivo.

O `rodar_simulacao.sh` não sobe o `cartographer_occupancy_grid_node` (o `/map` nunca
existiu no run ao vivo — só `/submap_list`). O `rodar_replay.sh` sobe esse node também, só
para gerar `/map` para o RViz.

## Passo 1 — abrir o RViz (ANTES do rodar_replay.sh)

Em um terminal:

```bash
source /opt/ros/humble/setup.bash
cd tests          # a partir da raiz do mapping_cartographer
rviz2 -d replay/fsds_replay.rviz --ros-args -p use_sim_time:=true
```

Abrir antes garante que os displays já estão assinando os tópicos (`/map`,
`/trajectory`, `/cone_markers`, `/fsdsLidar3D_filtered`) quando o replay começar a
publicar — como `/tf_static` é "latched" (ver `qos_overrides.yaml`), ele chega
mesmo assim mesmo se o RViz abrir depois, mas os outros tópicos não.

## Passo 2 — rodar o replay

Em outro terminal:

```bash
cd tests          # a partir da raiz do mapping_cartographer
./rodar_replay.sh
```

Variações:
- `./rodar_replay.sh --rate 2.0` — toca o bag 2x mais rápido.
- `./rodar_replay.sh --no-viz` — sem `viz_node.py` (RViz fica só com `/map` e `TF`).
- `./rodar_replay.sh <pasta_do_bag>` — usa outro bag (default:
  `runs/20261107_145701/bag`).

O script cria uma pasta nova em `runs/replay_20261107_145701_<data_hora>/`
(nunca sobrescreve o run original), com os `.log` de cada nó e o `loopMonitor.jsonl`
do replay. Ctrl+C encerra tudo de forma limpa (mesma lógica de `kill_pipeline` do
`rodar_simulacao.sh`).

**Não rodo o replay nem o RViz por você** — os comandos acima são para você executar
nos seus próprios terminais.

## Passo 3 — conferir no RViz

Critério: sem erros de TF no terminal do RViz/`tf2_echo` nos primeiros 60 s do
replay, e o `/map` visivelmente fechando o laço depois da volta 1.

```bash
# em outro terminal, se quiser confirmar manualmente a TF reconstruída:
ros2 run tf2_ros tf2_echo odom base_link
```

## Passo 4 — comparar o erro de localização com o run original

`analyze_runs.py` **não serve aqui**: ele só reconhece uma pasta de run se existir
`carNode.jsonl` nela, e a quebra por volta depende do campo `lap` dos eventos do
CarNode — que não roda no replay (CarNode conecta ao FSDS ao iniciar, fora do
escopo deste replay). Por isso `tests/replay/compare_runs.py` separa as voltas
sozinho, direto do `loopMonitor.jsonl`: usa a pose de ground truth (campo `gt` dos
eventos `slam_status`) e marca o fim de uma volta quando o carro volta a menos de
5 m da largada depois de ter se afastado mais de 50 m dela. Como os dois runs vêm do
mesmo bag, as voltas coincidem entre original e replay.

```bash
python3 replay/compare_runs.py \
    ../runs/20261107_145701 \
    ../runs/replay_20261107_145701_<data_hora_do_replay>
```

Imprime uma tabela por volta, lado a lado (original vs. replay):
- `err_map_m`: mediana e p95 (erro map->base_link vs. GT, 1 Hz)
- `err_map_alinhado_m`: último valor da volta (erro de FORMA do mapa, sem o giro
  global do frame `map` — ver `rigid_align_2d` em `loop_monitor.py`)
- `ate_alinhado_mediana_m`: último valor da volta
- `jumps>1m`: número de `map_odom_jump` com `dxy > 1 m` na volta (otimizações do
  pose graph que deslocaram `map->odom` mais que 1 m)
- `closures`: número de `loop_closure` na volta

Critério: esses campos devem ficar parecidos entre replay e original, volta a volta.

## Limitações conhecidas

- O timestamp da TF `odom->base_link` reconstruída usa o `header.stamp` de
  `/imu/odometry`, não o `self.arrival_msg` exato que o `sbg_mock.py` usava ao vivo
  (captura + `device_latency_ms`, ~5 ms) — essa diferença não é recuperável do bag.
- `/map` e `loopMonitor.jsonl` com erro vs. GT só existem no replay porque
  adicionamos `cartographer_occupancy_grid_node` e mantivemos `loop_monitor.py`
  rodando (nenhum dos dois altera `rodar_simulacao.sh`/o pipeline ao vivo).
- A detecção de volta em `compare_runs.py` é geométrica (raio da largada), não usa
  cruzamento de linha de chegada como o CarNode — pode variar em ±1 evento de
  `slam_status` (≈1 s) perto do limiar, mas é consistente entre original e replay
  porque os dois usam o mesmo `/gt/odom` do mesmo bag.
