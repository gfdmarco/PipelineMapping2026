# Teste manual no FSDS: 5 voltas com SLAM + EXPLORE→TRACK

Objetivo: confirmar no FSDS o que o simulador 2D validou na lógica e medir o
que ele não consegue medir: o **Cartographer de verdade**, o **YOLO + LiDAR** e a
**física do PhysX**.

## 0. Antes de tudo (uma vez)

```bash
source /opt/ros/humble/setup.bash
source ~/Mapping2026/SLAM/SLAM/install/setup.bash     # cartographer_ros_msgs etc.
cd ~/Mapping2026/Pipeline/src/autonomous_vehicle
python3 -m pytest test/test_conventions.py -q          # 9 passed
```

Os originais estão em `*.bak_20261009` ao lado de cada arquivo. O
`autonomous_vehicle` também tem git, então `git diff` mostra tudo o que mudou.

## INS: SBG Ellipse2-D simulado (desde 23/10)

A odometria, a IMU e a TF `odom->base_link` não vêm mais do bridge: vêm do
`sbg_mock.py`, que publica exatamente o que o driver do SBG publica no carro
(`/imu/odometry`, `/imu/data`, `/imu/velocity`, `/imu/nav_sat_fix`, TF
`odom->base_link` e a TF estática `utm->odom`). Parâmetros em `sbg_mock.yaml`,
no mesmo formato do YAML do driver. No carro: `sbg_device` no lugar do mock.

- `INS_ERROR=ins` (padrão): erros do Ellipse2-D (datasheet). `drift`: o modelo
  antigo, para comparar com runs até 22/10. `gt`: perfeito.
- Nos primeiros `nav_position_delay_s` (5 s) a INS ainda está alinhando: não
  há `/imu/odometry` nem TF `odom`, e o CarNode fica freado (`[EV ins_stale]`).
- O frame `odom` agora é geográfico, como no carro: origem no 1º fix, rumo
  verdadeiro e posição em grade UTM (~0,8° de convergência em Campinas). O
  "erro odom" das ferramentas usa `/sbg_mock/odom_in_world` (a INS no frame
  do GT).

## 1. Diagnóstico de 30 s (carro parado ou no manual)

Terminal 1 (com o FSDS aberto no mapa):
```bash
cd ~/Mapping2026/Tests/Tests && ./run.sh --no-car
```
Terminal 2:
```bash
python3 ~/Mapping2026/Tests/Tests/diag_check.py
```
Ande devagar com o carro no teclado durante os 30 s. Todos os itens devem dar **PASS**:

| Linha | Se der FAIL |
|---|---|
| LiDAR na faixa do Cartographer | conferir a TF do `run.sh` (0.45 / 0.55) e o `min_z`/`max_z` do `.lua` contra o `Lidar1` do settings.json **em uso** |
| TF map->odom | ver `runs/<data>/cartographer.log` ("Dropped empty horizontal range data" = sem pontos) |
| `/imu/odometry`, `/imu/data`, `/imu/velocity` ~25+ Hz | `runs/<data>/sbg_mock.log`; a INS só publica odometria depois de 5 s |
| TF base_link -> imu_link | a estática do `run.sh` não subiu |
| IMU acc z ~ +9.8 / giro / acc x, y | convenção ENU/FLU errada no `sbg_mock.py` (no carro: `output.use_enu: true`) |
| cones detectados vs reais < 0.6 m | > 1 m: eixo ou offset errado (FOV/largura da câmera em `camera_fov_deg`/`image_width`) |
| cor detectada = real | ~0%: trocar `REFEREE_COLOR_TO_ID` no `main.py` |

**Não siga para o passo 2 com FAIL**: a volta de teste não vai provar nada.

## 2. Cinco voltas

```bash
cd ~/Mapping2026/Tests/Tests && ./run.sh
```
O CarNode dirige sozinho. Deixe completar 5 voltas e feche a janela do
map_viewer (ou dê Ctrl+C), e tudo encerra.

**No map_viewer, durante a volta 1 (EXPLORE):**
- vermelho (SLAM) colado no verde (real), com o cinza tracejado (odom) se afastando aos poucos
- triângulos do mapa em cima dos círculos vazados (cones reais), com o azul à **esquerda** do sentido de percurso
- painel: "erro SLAM" abaixo de ~0.3 m, "erro odom" crescendo

**Ao fechar a volta 1:**
- terminal: `[EV lap_closed] lap=1 method=pose_largada ...`, depois `[EV traj_build] ...` e `[EV mode_switch] frm=EXPLORE to=TRACK`
- map_viewer: aparece a linha roxa (trajetória global) e o modo muda para TRACK
- se aparecer `traj_build_fail`, o motivo vem no campo `fail=`
  (`poucos_cones`, `poucos_midpoints`, `laco_nao_fechou`); ele tenta de novo a cada 2 s

**Voltas 2 a 5 (TRACK):**
- `[EV lap_closed] method=progresso` uma vez por volta, com `lap_time` caindo
- `[EV loop_closure]` no terminal do loop_monitor quando o carro volta a trechos já vistos
- `[EV map_odom_jump]`: o tamanho do salto (`dxy`) é o que o simulador previu como ponto fraco (média 0.8 m)
- `track_fallback` não deve aparecer; se aparecer, a localização saiu mais de 3 m da trajetória

**Valores de referência do simulador 2D** (pista diferente e física diferente, então compare a tendência, não o número):
volta 1 ≈ 2× a volta rápida; erro da pose map < 0.1 m depois do 1º loop closure;
RMSE do mapa da volta 1 entre 0.1 m (SLAM ideal) e 0.4 m (Cartographer com deriva).

## 3. Depois

```bash
cd ~/Mapping2026/Tests/Tests/analysis
python3 analyze_runs.py ~/Mapping2026/runs/<data_hora>
python3 make_dashboard.py ~/Mapping2026/runs/<data_hora>/summary.json
# abre ~/Mapping2026/runs/<data_hora>/dashboard.html no navegador
```

Me mande a pasta `~/Mapping2026/runs/<data_hora>` inteira (os `.jsonl` e os
`.log`) que eu comparo com o lote do simulador.

## O que cada arquivo de log tem

| Arquivo | Conteúdo |
|---|---|
| `carNode.jsonl` | todo frame do pipeline (modo, cones, rota, comando, poses), voltas, builds, snapshots do mapa e da trajetória |
| `fsdsBridge.jsonl` | percepção por frame (latência, cones), checks de LiDAR, cones reais (`gt_track`), referee (DOO, voltas) |
| `sbgMock.jsonl` | INS × ground truth a 10 Hz (evento `odom`), alinhamento (`ins_status`), UTM do 1º fix, check da IMU |
| `loopMonitor.jsonl` | loop closures, saltos do map→odom, erro map/odom vs GT a 1 Hz |
| `cartographer.log` | saída crua do Cartographer (com `log_matches` ligado) |
| `fsds_cartographer.lua` | cópia da configuração usada naquele run |
