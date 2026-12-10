# CLAUDE.md

Mapeamento da Unicamp E-Racing Driverless: Cartographer 2D, mapa de cones e missão EXPLORE→TRACK, no FSDS. Convenções completas na skill `ros2-mapeamento` (`.claude/skills/`). Em conflito com a skill genérica `ros2`, ela tem prioridade.

## Estrutura

- `src/pipeline/autonomous_vehicle/`: pacote do carro (CarNode, `core.py`, `coneMapper`, `pathPlanning`, `globalPlanning`, `control`, `localMemory`, `odom2d`, `cloud_leveler`, `frames.py`).
- `src/slam/` (pacote `mapping_slam`): `config/` com os 3 `.lua`; `mapping_slam/` com a troca para localização pura (A10 v2).
- `src/simulacao/` (pacote `mapping_simulacao`): ponte com o FSDS (`main.py`) e INS simulada (`sbg_mock.py`). `telemetry.py` e `ground_filter.py` existem só no `autonomous_vehicle`: a simulação depende dele, nunca o contrário.
- O `tests/rodar_simulacao.sh` (e o `rodar_lote.sh`) sobe os nós por `ros2 launch mapping_simulacao sim.launch.py` (inclui o `slam.launch.py` do `mapping_slam`) e precisa do workspace compilado na raiz (`colcon build --symlink-install`). Os `tests/rodar_replay*.sh` ainda rodam do código-fonte, pelo `PYTHONPATH` (`python3 -c "from <pacote>.<módulo> import main; main()"`).
- `tests/`: `rodar_simulacao.sh`, `rodar_replay.sh`, `rodar_replay_localizacao.sh` e as pastas `monitores/`, `replay/`, `analysis/`, `offline/`, `sim2d/`, `unitarios/`. Como rodar: `tests/README.md`.
- `docs/`: `BASELINE.md` (números e runs), `GLOSSARIO.md` (termos e siglas), `INTERFACES.md` (contrato dos cones), `TESTE_FSDS.md`, `registros/`. O histórico não é reescrito.
- `runs/`: saída dos runs, fora do git. Não editar.
- O `mapping_engine` (FSDS, `fsds`, `settings.json`, YOLO) fica ao lado (`../mapping_engine`) ou em `MAPPING_ENGINE_DIR`.
- Nenhum caminho fixo: `.sh` e `.py` acham a raiz por `.mapping_root` ou `MAPPING_ROOT`.

## Forma de trabalho

- Branch `feat/...` ou `fix/...` → commits → PR → revisão → `main`. Nada direto na `main`.
- Não alterar nada sem pedido. `git push`, `sudo` e instalação ficam com o Gabriel.
- Se o código contradisser a skill ou um documento, o código vence: confira e avise da divergência.
- Toda mudança de comportamento precisa de validação (run no FSDS, replay ou os dois). Diga como validar, não só o que mudar.
- Mudança no `.lua` passa pelo `tests/offline/`. Mudança no EXPLORE se valida nas duas pistas (TrainingMap e CompetitionMap1).
- Ruído entre replays iguais: ±0,5 m. Compare pelo erro lateral.

## Regras técnicas (da skill `ros2-mapeamento`)

- PC: ROS 2 Humble. Carro: Jetson com **Foxy**. Antes de usar uma API, flag ou formato, confirme que existe no Foxy.
- Mundo REP-103 (ENU, y à esquerda). **`frames.py` é a fonte única dos eixos**: nada de rotação escrita à mão. Numa revisão, escreva "entra em [frame/ordem/sinal], sai em [...]".
- Cones: contrato em `docs/INTERFACES.md` (PoseArray, x frente, y esquerda, z = cor, carimbo da captura, `qos_profile_sensor_data`).
- TFs: `map → odom` (Cartographer) → `base_link` (SBG/`sbg_mock`). Consulte a TF **no carimbo da medição**, não em "agora".
- Cartographer 2D com IMU desligada e `min_score` = 0,80. Os pesos do `.lua` vieram de algoritmo genético.
- CarNode: `self.lock` só para trocas rápidas (copiar com lock, calcular sem lock, trocar com lock). `slam_lock` vem antes do `self.lock`, e o controle nunca pega o `slam_lock`.
- Armadilhas: nome diferente entre `declare_parameter` e `get_parameter`; callback pesado bloqueando o executor; `None` sem guarda; `cartographer_node` sobrando de outro run; assinatura `reliable` contra publicador `best_effort`.
