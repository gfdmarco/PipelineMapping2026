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
