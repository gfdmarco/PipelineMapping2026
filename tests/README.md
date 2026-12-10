# tests/: como rodar, reproduzir e analisar

Todos os comandos partem desta pasta (`tests/`). Os scripts acham a raiz do projeto sozinhos (`.mapping_root` ou `MAPPING_ROOT`) e o `mapping_engine` em `../mapping_engine` (ou em `MAPPING_ENGINE_DIR`). Eles carregam o ROS 2 Humble se ele ainda não estiver carregado.

O `rodar_simulacao.sh` (e, por ele, o `rodar_lote.sh`) sobe os nós pelo launch, a partir do workspace compilado na raiz (Fase 6, item 3). Compile uma vez, e de novo só quando mudar `setup.py` ou `package.xml` ou criar arquivo novo:

```bash
cd ..   # raiz do mapping_cartographer
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

Com `--symlink-install` o install aponta para o `src/` e uma edição vale sem recompilar. Sem ele, o script recusa rodar com o install desatualizado (o run gravaria o commit do `src/` e rodaria outro código). Os scripts de replay (`rodar_replay*.sh`) ainda rodam do código-fonte, pelo `PYTHONPATH`.

Termos e siglas (replay, lote, `voltas.csv`, `err_map`, T2, modo b...): [`docs/GLOSSARIO.md`](../docs/GLOSSARIO.md).

Validação de uma mudança: os testes T0 a T4 (definições, comandos e critérios) estão em [`docs/TESTES.md`](../docs/TESTES.md).

## Antes de rodar no FSDS

1. Abra o simulador pelo `mapping_engine/abrir_fsds.sh` e escolha a pista (TrainingMap ou CompetitionMap1).
2. **Espere a pista carregar** e o carro aparecer. Se o `rodar_simulacao.sh` subir antes disso, a ponte não conecta e aparecem `ECONNREFUSED` e `Retry connection over the limit`.

## `rodar_simulacao.sh`: run ao vivo

```bash
./rodar_simulacao.sh [opções]
```

Ele valida as opções, confere o install, encerra os processos que sobraram de um run anterior, cria o run e chama `ros2 launch mapping_simulacao sim.launch.py` (`src/simulacao/launch/`). O launch sobe, nesta ordem: as TFs estáticas `base_link→lidar_link` e `base_link→imu_link`, a ponte com o FSDS (`fsds_bridge`), a INS simulada (`sbg_mock`), espera a INS alinhar (`esperar_topico`, até 60 s), sobe `odom2d`, `cloud_leveler`, o Cartographer e o `troca_v2` (`slam.launch.py`, do `mapping_slam`), o `ros2 bag record`, o `loop_monitor`, o `viz_node`, o CarNode e o `map_viewer`. Se um nó essencial terminar (ponte, `sbg_mock`, `odom2d`, `cloud_leveler`, TFs, Cartographer, `troca_v2`, rosbag ou CarNode), o launch inteiro encerra e o CarNode freia.

O launch também roda sozinho (`ros2 launch mapping_simulacao sim.launch.py --show-args` lista os argumentos: `mapa`, `params`, `ins_error`, `carro`, `viewer`, `gravar_bag`, `monitores`, os `.lua`...). Avulso, ele mesmo cria o run, mas não confere o install nem faz o encerramento ordenado no Ctrl+C.

| Opção | O que faz |
|---|---|
| (nenhuma) | pipeline completo, com o CarNode dirigindo. Sempre com a troca para localização pura (A10 v2): mapeia as voltas 1 a 3 e troca sozinho (modo b, `fsds_cartographer_janela25.lua`). Se a troca abortar antes do finish, avisa e segue mapeando. Detalhes em `src/slam/README.md`. A antiga opção `--localizacao` agora dá erro |
| `--no-car` | sem CarNode: o carro fica parado ou você dirige pelo teclado |
| `--no-viewer` | sem o `map_viewer` (matplotlib), para runs longos. Encerra com Ctrl+C |
| `--no-bag` | não grava o rosbag (a gravação ocupa ~0,5 MB/s) |
| `--mapa <nome>` | nome do mapa aberto no FSDS, entregue ao CarNode no parâmetro `mapa`. Válidos: `TrainingMap`, `CompetitionMapTestday1` a `3`, `CompetitionMap1` a `3` e `CustomMap`; outro nome para o script. Sem `--mapa`: `desconhecido` |
| `--params <yaml>` | parâmetros do CarNode: planejador global (`planner.*`) e os de ajuste do nó. Padrão: `src/pipeline/autonomous_vehicle/config/planner_sim.yaml`. O YAML usado é copiado para o run; os valores são lidos só na subida (mudar com o nó rodando é recusado). O script confere o YAML antes de subir o pipeline e para se houver chave desconhecida, valor sem ponto decimal ou valor incoerente |
| `INS_ERROR=ins` | padrão: erros do SBG Ellipse2-D |
| `INS_ERROR=drift` | o modelo de deriva antigo, para comparar com runs até 22/10 |
| `INS_ERROR=gt` | INS perfeita, para depuração |

`ODOM_MODE` ainda é aceito no lugar de `INS_ERROR`. Exemplo: `INS_ERROR=gt ./rodar_simulacao.sh --no-bag`.

**Saída:** `../runs/<data_hora>/`, com os `.jsonl` (`carNode`, `fsdsBridge`, `sbgMock`, `loopMonitor`), os `.log` de cada nó (symlinks para os logs do launch em `ros_log/`, com cada linha prefixada por `[<nó>-<N>] `), a cópia dos `.lua` e dos YAML usados (CarNode, `sbg_mock.yaml`, `odom2d.yaml`, `cloud_leveler.yaml`, `troca_v2.yaml`, `fsds_bridge.yaml`), o bag em `bag/` e o `LAUNCH_PID`. O caminho do run atual fica em `../runs/CURRENT`. O que cada arquivo tem está no fim do [`docs/TESTE_FSDS.md`](../docs/TESTE_FSDS.md).

### Encerrar

Feche a janela do **map_viewer**, espere o terminal mostrar `Logs em ...` e só depois feche o FSDS.

O Ctrl+C também encerra direito: o launch roda num grupo de processos próprio, então o sinal chega só ao script, que faz a consulta final da trajetória 0 (`fim_troca`) antes de encerrar o launch. Com `--no-viewer`, é o jeito de encerrar. (Até a Fase 6 o Ctrl+C perdia essa consulta: pendência do `docs/BASELINE.md`, 07/12.)

### Diagnóstico de 30 s

Antes de um teste de voltas, com o FSDS aberto:

```bash
./rodar_simulacao.sh --no-car          # terminal 1
python3 monitores/diag_check.py        # terminal 2
```

Todos os itens precisam dar PASS. A tabela do que fazer em cada FAIL está no [`docs/TESTE_FSDS.md`](../docs/TESTE_FSDS.md).

## `rodar_lote.sh`: vários mapas em sequência

```bash
./rodar_lote.sh [opções]
```

Para cada mapa, ele fecha o FSDS que estiver aberto, abre o FSDS direto na pista (sem passar pelo menu), espera o referee ter cones e sobe o `rodar_simulacao.sh --no-viewer --mapa <mapa>`. Quando o `fsdsBridge.jsonl` do run tiver N eventos `lap_summary`, ele encerra o run e passa ao próximo mapa. No fim, fecha o FSDS e roda o `analysis/tabela_voltas.py` com todos os runs. Não precisa abrir o FSDS antes.

| Opção | O que faz |
|---|---|
| (nenhuma) | os 7 mapas (`TrainingMap`, `CompetitionMapTestday1` a `3`, `CompetitionMap1` a `3`), 10 voltas cada (com a troca para localização pura, padrão do `rodar_simulacao.sh`) |
| `--voltas <n>` | voltas por mapa (padrão 10) |
| `--mapas "<m1> <m2> ..."` | só esses mapas, nessa ordem. Ex.: `--voltas 2 --mapas "TrainingMap CompetitionMap1"` para um teste rápido |
| `--params <yaml>` | repassado ao `rodar_simulacao.sh` |
| `--no-bag` | repassado ao `rodar_simulacao.sh` (sem rosbag) |
| `--timeout-volta <s>` | desiste do mapa se passar esse tempo sem volta nova (padrão 240 s; a 1ª volta ganha +120 s pela subida e pela exploração) |
| `--permitir-alterado` | roda mesmo com a árvore do git suja (só para teste) |
| `CUSTOM_MAP_PATH=/abs/pista.csv` | variável de ambiente: acrescenta o `CustomMap` com essa pista (caminho absoluto) |

A árvore do git precisa estar **limpa**: um lote com `codigo_alterado=true` não serve de baseline, então o script recusa antes de abrir o FSDS. Commite antes ou use `--permitir-alterado`.

**Saída:** `../runs/lote_<data_hora>/`, com `resumo.tsv` (mapa, run, voltas, status, duração), `voltas.csv` (da `tabela_voltas.py`), `<mapa>.log` (saída do `rodar_simulacao.sh`) e `fsds_<mapa>.log`. Cada run continua na sua pasta em `../runs/<data_hora>/`. Status no `resumo.tsv`: `ok`, `timeout`, `run_morreu`, `run_nao_subiu` ou `fsds_nao_abriu`.

**Encerrar no meio:** Ctrl+C no terminal do lote. Aqui ele é o jeito certo: o lote manda SIGTERM só para o `rodar_simulacao.sh`, cujo cleanup fecha o bag e a troca como ao fechar o viewer; os nós ficam em outra sessão e não recebem o sinal. Depois ele fecha o FSDS e monta a tabela com o que já rodou.

Teste sem FSDS e sem ROS (FSDS e `rodar_simulacao.sh` falsos), da raiz do repositório:

```bash
python3 -m pytest tests/unitarios/test_rodar_lote.py
```

## Runs para debug

Os runs ficam nas Releases do GitHub, nas tags `runs-referencia` e `runs-recentes`: https://github.com/gfdmarco/mapping_cartographer/releases. Baixe o `.tar.gz` e extraia, a partir da raiz do repositório, com:

```bash
tar xzf ~/Downloads/<arquivo>.tar.gz -C runs/
```

O replay padrão precisa do `20261107_145701`. O `compare_v2.py` precisa também do `fase_b_20261107_145701_20261122_014626`.

## Replay: reproduzir um run sem o FSDS

O bag de um run é tocado de novo pelo mesmo Cartographer. Os bags de referência precisam estar em `../runs/` (o padrão é `../runs/20261107_145701/bag`).

```bash
./rodar_replay.sh [--rate R] [--no-viz] [pasta_do_bag]
```

| Opção | O que faz |
|---|---|
| `--rate R` | toca o bag R vezes mais rápido (padrão 1.0) |
| `--no-viz` | sem `viz_node.py` |
| `pasta_do_bag` | outro bag no lugar do padrão |

Abra o RViz **antes** (`rviz2 -d replay/fsds_replay.rviz --ros-args -p use_sim_time:=true`). O passo a passo está em [`replay/README.md`](replay/README.md). A saída vai para `../runs/replay_<run>_<data_hora>/`.

```bash
./rodar_replay_localizacao.sh --modo a|b [--lua arquivo.lua] [pasta_do_bag]
```

Mapeia e troca para localização pura numa execução só, com o bag tocando do início ao fim. `--modo b` é o que vale desde 07/12. `--lua` troca o `.lua` de mapeamento (caminho absoluto ou relativo a `src/slam/config`) e só vale no modo b. `--help` mostra o cabeçalho do script.

O mesmo replay (modo b) pelo launch, com o workspace compilado (`colcon build --symlink-install` na raiz) e `source install/setup.bash`:

```bash
ros2 launch mapping_simulacao replay.launch.py bag:=../runs/20261107_145701/bag [taxa:=1.0] [map_lua:=fsds_cartographer_janela25.lua]
```

O run sai em `../runs/v2_b_<run>_<data_hora>_<lua>/`, com os mesmos arquivos do script; os logs ficam na pasta de log do ROS (`ROS_LOG_DIR`, padrão `~/.ros/log`) e `<nome>.log` no run é um symlink para eles. O launch encerra sozinho quando o bag acaba. Ele não encerra sobras de outros runs: confira antes com `pgrep -af cartographer_node`. Só no PC (Humble): o `--clock` não existe no Foxy.

Alguns ajustes dependem do relógio de parede. O replay da memória de cones, por exemplo, exige `--rate 1` (ver `docs/registros/memoria_cones.md`).

## Análise

| Comando | O que faz |
|---|---|
| `python3 analysis/analyze_runs.py <run> [-o saida]` | métricas de um run (ou de uma pasta com vários): voltas, mapa, pose, cones derrubados. Gera `summary.json` e `runs.csv` |
| `python3 analysis/make_dashboard.py <saida>/summary.json -o <saida>/dashboard.html` | dashboard HTML. Também aceita `--compare` e `--notes` |
| `python3 analysis/relatorio_freios.py <run> [-o arquivo.xlsx]` | planilha de velocidade e frenagens para a divisão de Freios (precisa de `rosbags`, `openpyxl`, `scipy` e `matplotlib`) |
| `python3 replay/compare_runs.py <run_a> <run_b>` | compara dois runs volta a volta (err_map, saltos, loop closures) |
| `python3 replay/compare_v2.py <run_v2> <fase_b_v1> <pasta_do_bag>` | mede um replay da A10 v2 contra a Fase B da v1 |
| `python3 replay/refaz_mapa.py --snapshot N --live <run>` | mede o mapa gravado ao vivo (confirmados, duplicados, RMSE). Também `--check` e `--poses nos\|gt` |
| `python3 replay/salva_nos.py [pasta_do_run]` | salva os nós da trajetória 0 depois da troca de um replay (usado pelo `refaz_mapa.py`) |
| `python3 replay/vinculos_v2.py <run_v2> ... [--bag B]` | loop closures aceitos pelo Cartographer num run da v2 |
| `python3 replay/avalia_rota_bag.py <run> [--mem S] [--json]` | rota local com e sem memória de cones, contra o centro da pista, na volta 1 |

A contagem de cones derrubados por volta do `analyze_runs.py` não usa o referee. Só o total está certo (ver `docs/BASELINE.md`, 07/12).

## Testes sem simulador

```bash
# Convenções de eixos do pacote
cd ../src/pipeline/autonomous_vehicle && python3 -m pytest test/test_conventions.py -q

# Testes offline do CarNode (contra o pacote real em src/pipeline)
source /opt/ros/humble/setup.bash
python3 unitarios/test_reproject_offline.py
python3 unitarios/test_build_offline.py
python3 unitarios/test_memoria_offline.py
python3 unitarios/test_contrato_offline.py --alvo novo
```

- **sim2d** (`sim2d/sim2d.py`): roda o mesmo `Mission` do CarNode num mundo 2D simplificado, sem Cartographer. Serve para testar a lógica em massa. `sim2d/sim2d_memoria.py` acrescenta percepção esparsa, com e sem memória de cones. As opções estão na docstring de cada um.
- **offline** (`offline/`): a biblioteca do Cartographer sem ROS, para testar uma mudança no `.lua` em segundos. Ver [`offline/README.md`](offline/README.md).

## Erros comuns

| Sintoma | Causa e solução |
|---|---|
| `ECONNREFUSED` e `Retry connection over the limit` na ponte | O FSDS não estava aberto ou a pista ainda não tinha carregado. Encerre, espere a pista carregar e rode de novo |
| `ERRO: .../mapping_engine/... nao encontrado` | O `mapping_engine` não está ao lado desta pasta. Clone-o lá ou defina `MAPPING_ENGINE_DIR` |
| `ERRO: --localizacao nao existe mais` | A troca para localização pura agora é o padrão: rode sem a opção |
| `ERRO: .../install/setup.bash nao encontrado` | O workspace não foi compilado: `colcon build --symlink-install` na raiz |
| `ERRO: o install nao bate com o codigo-fonte` | O install é de outro código (compilado sem `--symlink-install`, ou arquivo novo). Rode `colcon build --symlink-install` na raiz |
| `<nó> terminou (codigo N): encerrando o launch` | Um nó essencial morreu e o run encerrou. Veja `<nó>.log` no run |
| `AVISO: /imu/odometry nao apareceu em 60 s` | A INS simulada não alinhou. Veja `runs/<data_hora>/sbg_mock.log` |
| `[EV ins_stale]` e o carro freado nos primeiros segundos | Normal: a INS leva 5 s para alinhar (`nav_position_delay_s`) |
| Duas trajetórias no viewer (a "teia de aranha") | Sobrou um `cartographer_node` de outro run. O script encerra as sobras ao começar. Confira com `pgrep -af cartographer_node` |
| `ERRO A10: ...` | A troca falhou: o script freou o carro e o launch encerrou o run. Veja `troca_v2.log` e `eventos_v2.jsonl` no run |
| `troca_v2 terminou (codigo N): encerrando o launch` | O `troca_v2` morreu (sem ele o Cartographer fica sem dados): o run encerra e o CarNode freia. Veja `troca_v2.log` |
| `local_memory_s:=0` rejeitado | O Humble não aceita o inteiro: use `local_memory_s:=0.0` |
| `ERRO: bag nao encontrado em ...` no replay | Copie o run de referência para `../runs/` ou passe a pasta do bag |
