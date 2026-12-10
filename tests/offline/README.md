# Cartographer offline (sem ROS)

Roda a **biblioteca do Cartographer** (a mesma que o `cartographer_node` usa) sobre dados
gravados ou sintéticos e mede o erro contra o ground truth. Serve para testar uma mudança
no `.lua` em segundos, sem abrir o FSDS.

| Arquivo | O que faz |
|---|---|
| `carto_offline.cc` | alimenta o Cartographer com odometria + nuvens, igual ao cartographer_ros (tracking = base_link, TF do LiDAR 0.45/0.55) |
| `bag_to_offline.py` | rosbag2 gravado no FSDS → `odom.csv`, `gt.csv`, `clouds.bin`, `stats.txt` |
| `synth_fsds.py` | dados sintéticos com a geometria real: cones e trajeto de um run, Lidar1 antigo (4 feixes, ±5°, 180°; **pendência:** o `settings.json` atual tem 32 feixes, ±15°, e o `synth_fsds.py` ainda não foi alterado), arfagem, ruído, deriva, atraso de horário |
| `make_laps.py` | trajeto de N voltas completas na pista real (para testar loop closure) |
| `level_clouds.py` | aplica o mesmo nivelamento de chão da bridge (`autonomous_vehicle/ground_filter.py`) |
| `eval.py` | erro cru, erro **alinhado** (forma do mapa) e RPE a cada 10 m |
| `run_variants.sh` | roda várias variações do `.lua` no mesmo conjunto de dados |

```bash
sudo apt install ros-humble-cartographer   # se ainda nao tiver a lib
mkdir build && cd build && cmake .. -DCMAKE_PREFIX_PATH=/opt/ros/humble && make
cd .. && mkdir -p configs out && cp /opt/ros/humble/share/cartographer/configuration_files/*.lua configs/
cp ../../src/slam/config/fsds_cartographer.lua configs/base.lua
python3 bag_to_offline.py ../../runs/bag_volta_gt dados
./build/carto_offline configs base.lua dados/odom.csv dados/clouds.bin out/teste
python3 eval.py out/teste dados teste
```
