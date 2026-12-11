# A10 v2: troca automática para localização pura numa execução só (replay)

A v1 (`docs/registros/localizacao_v1.md`) usou duas execuções: a Fase A pausava o bag no fim da volta 3, detectado pelo GT, e a Fase B recomeçava com `--start-offset`. Ao vivo não dá para pausar o bag, e não existe GT. A v2 faz a troca **com o bag tocando sem parar** e decide **só com a pose do próprio Cartographer**. O GT é usado apenas pelo `compare_v2.py`, para medir.

Da v1 são reaproveitados, sem edição: `src/slam/config/fsds_cartographer_localization.lua`, `tests/replay/static_tf_replay.py` e as funções de pose do `fase_b_start.py`, que desde a Fase 6 ficam no `mapping_slam/pose_util.py` (sem `rosbag2_interfaces`, que não existe no Foxy). Também se reaproveita o `tests/replay/compare_runs.py`.

Esta pasta é o pacote ROS 2 `mapping_slam` (Fase 6): os `.lua` em `config/` e o código em `mapping_slam/`. No run ao vivo, o `troca_v2` e o Cartographer sobem pelo `launch/slam.launch.py`, incluído pelo `sim.launch.py` do `mapping_simulacao` (o `tests/rodar_simulacao.sh` chama esse launch). Os scripts de replay de `tests/` ainda rodam do código-fonte, pelo `PYTHONPATH` (`python3 -c "from mapping_slam.troca_v2 import main; main()"`). Sem `loc_config_dir`, o `troca_v2` usa `share/mapping_slam/config` (instalado pelo colcon) e, fora do índice do ament, `src/slam/config`.

| Arquivo | O que faz |
|---|---|
| `troca_v2.py` | Porta de nuvens e odometria, detecção do fim da volta 3 e da reta, sequência de troca, acompanhamento da trajetória 0 |
| `svc_util_mt.py` | Esperas de serviço/condição com 20 s e erro claro, para uso fora do executor |
| `tests/rodar_replay_localizacao.sh` | Sobe tudo, reinicia o Cartographer no modo (a) e encerra tudo em qualquer saída |
| `tests/replay/compare_v2.py` | Voltas 4–17 contra a v1; métricas da troca |
| `tests/replay/vinculos_v2.py` | Vínculos aceitos pelo Cartographer (log): os que discordam da pose, por volta, e quais viraram salto |
| `src/slam/config/fsds_cartographer_janela25.lua` | Cópia do lua de mapeamento com `linear_search_window` = 2,5 m (teste no modo b) |
| `tests/rodar_simulacao.sh` | Liga a v2 em todo run (ver "Ao vivo") |

## Os dois desenhos (`--modo a|b`)

| | (a) finish + write_state + reinício com `-load_frozen_state` | (b) finish + start_trajectory no mesmo nó |
|---|---|---|
| Trajetória 0 | FROZEN: constante no Ceres, igual à v1 | FINISHED: continua sendo otimizada, puxada pelas restrições da trajetória 1 |
| POSE_GRAPH | do lua de localização | fica o do lua de mapeamento: o `start_trajectory` só lê opções de trajetória (`node.cpp:591`) |
| `/tracked_pose` | sim | não (as opções do nó vêm do lua de mapeamento) |
| Tempo sem `map->odom` (estimado) | segundos: estabilidade + write_state + reinício + carga do pbstream | ~0,1–0,3 s |

## Achados do código (Cartographer 2.0.9004 / cartographer_ros 2.0.9002)
- `finish_trajectory` apaga o `sensor_bridge` (`map_builder_bridge.cpp:151`). O `map->odom` some na hora e só volta com o 1º SLAM local da trajetória 1.
- Só `-load_frozen_state` congela uma trajetória (`map_builder.cc:239`). Não existe serviço para congelar.
- O `initial_pose` do `/start_trajectory` é relativo ao **1º nó** da trajetória de referência (`node.cpp:616` + `pose_graph_2d.cc:1114`), como na v1.
- O frame local da trajetória 1 nasce no carimbo da **1ª nuvem** que ela consome (`local_trajectory_builder_2d.cc:115-119`, sem IMU). É até esse instante, t_C, que a pose do último nó é propagada.
- O Cartographer assina com `SensorDataQoS` (best_effort, KEEP_LAST 5, `node.cpp:68`). O coletor (`ordered_multi_queue.cc:126-146`) descarta a nuvem mais antiga que o início comum se a seguinte também não passar dele. Por isso a porta publica a odometria desde t_C − 0,2 s, depois C, depois o resto, em ordem de carimbo, uma mensagem a cada 5 ms.
- `write_state` não espera a otimização assíncrona enfileirada pelo finish (`pose_graph_2d.cc:635`, `:444-543`). A v1 também não esperava. As poses só mudam quando a otimização **termina**; enquanto ela roda, as consultas parecem estáveis. Por isso, no modo (a), o nó espera as poses da trajetória 0 **mudarem** e depois ficarem iguais em 2 consultas seguidas, com uma consulta a cada 0,25 s e **no máximo 3 s**. O evento `espera_otimizacao` registra o resultado, o tempo e quanto as poses andaram:
  - `estabilizou`;
  - `nao_estabilizou_em_3s`;
  - `otimizacao_nao_observada`: nada mudou em 3 s, e o nó segue para o `write_state` sem erro. `include_unfinished_submaps=True`, igual à v1.
- Ao receber SIGINT, o nó roda `FinishAllTrajectories` + `RunFinalOptimization` (`node_main.cc:70`). No modo (a), o nó antigo recebe **SIGKILL**, porque o estado já está salvo.
- Depois do SIGKILL, o servidor antigo pode continuar no grafo DDS. Por isso o nó novo é confirmado repetindo `/get_trajectory_states` (requisição nova a cada 0,5 s, até 20 s) até a trajetória 0 aparecer **FROZEN**.

## Decisão sem GT
- **Fim da volta 3:** pela TF `map->base_link`, a 20 Hz. A origem é a 1ª pose. Afastou-se mais de 50 m e voltou a menos de 5 m, três vezes: o mesmo critério da v1.
- **Reta:** |taxa de giro| < **8 °/s**, com o yaw de `/mapping/odom_2d` numa janela de 0,2 s, mantida por **0,5 s**. O limite é **40 m** depois do 3º cruzamento; passou disso, a troca acontece assim mesmo, com `reta=false`.
  - Nos dois bags (voltas 3 a 8), o cruzamento cai numa curva de ~30 °/s e a reta aparece entre 2,3 e 3,1 s depois, a 11–27 m.
  - Com 5 °/s o critério falha em várias voltas do bag 1.
- **Pose inicial:** desejada = L ∘ O(t_L)⁻¹ ∘ O(t_C), em 2D, com O = `/mapping/odom_2d` interpolado (60 s de histórico, a mesma odometria que o Cartographer consome, com o `yaw_offset` de 0,801°). Depois vem `relative = inv(A) * desejada`, sendo A o 1º nó da trajetória 0. A mesma conta feita com a TF `odom->base_link` é registrada só para comparação.

## Threads
O `MultiThreadedExecutor` (4 threads) gira a porta (um grupo), a detecção (outro grupo) e as respostas de serviço (`ReentrantCallbackGroup`). O `TransformListener` tem thread própria. A sequência de troca roda numa `threading.Thread` que nunca chama `spin` (`svc_util_mt.py`). Assim, nuvens, odometria e TF continuam chegando durante as chamadas de serviço.

## Como rodar
`--lua <arquivo>` troca o lua de mapeamento. O caminho pode ser relativo a `src/slam/config`, e a opção só vale no modo b (ver o teste abaixo).
```bash
cd tests          # a partir da raiz do mapping_cartographer
./rodar_replay_localizacao.sh --modo b ../runs/20261107_145701/bag
./rodar_replay_localizacao.sh --modo a ../runs/20261107_145701/bag
./rodar_replay_localizacao.sh --modo b ../runs/20261122_100543/bag
./rodar_replay_localizacao.sh --modo a ../runs/20261122_100543/bag
```
Cada execução cria `runs/v2_<modo>_<run_id>_<ts>/` com:
- `eventos_v2.jsonl`: cada passo, com `t_sim` e `t_wall`;
- `loopMonitor.jsonl`;
- `v2_tf/`: bag com `/tf` e `/tracked_pose`;
- `mapa_v2.pbstream` (modo a);
- os `.log` de cada nó e as sentinelas.

O RViz é opcional (`tests/replay/fsds_replay.rviz`, com `use_sim_time:=true`).

Todas as esperas têm 20 s e mensagem clara. Qualquer saída, inclusive Ctrl+C e erro, encerra **todos** os processos, inclusive o `ros2 bag play`: primeiro SIGINT, depois até 20 s de espera, depois SIGKILL, com aviso de quem precisou de KILL e uma conferência final.

## Comparar
```bash
python3 replay/compare_v2.py ../runs/v2_<modo>_20261107_145701_<ts> \
    ../runs/fase_b_20261107_145701_20261122_014626 ../runs/20261107_145701/bag
python3 replay/compare_v2.py ../runs/v2_<modo>_20261122_100543_<ts> \
    ../runs/fase_b_20261122_100543 ../runs/20261122_100543/bag
```
1. **Voltas 4–17:** `err_map` mediana e p95, v2 contra a Fase B da v1. FALHA só quando a mediana da v2 **piora** mais de 0,5 m contra a v1 (Δ > +0,5 m). Se melhora mais que isso, a volta aparece como "melhor" e passa. Aparece ALERTA se o p95 piorar mais de 0,5 m.
2. **Troca:**
   - tempo sem `map->odom`, em parede (chegada) e em sim (carimbo);
   - tempo do finish ao 1º `map->odom` novo;
   - marcos (write_state, reinício, start);
   - salto do `map->odom`;
   - erro de pm contra o GT no último instante antes, no primeiro depois e nas medianas de ±5 s.
3. **Cruzamentos:** os do Cartographer (a decisão) contra os do GT (Δt e Δm).
4. **Detalhes:**
   - gatilho (reta ou não);
   - taxa de giro em t_C;
   - diferença odom_2d × TF;
   - estabilidade antes do write_state (modo a);
   - deslocamento médio e máximo dos nós da trajetória 0 depois da troca (a cada 30 s e no fim). Deve dar 0 no modo (a); no modo (b) é o que mostra se o mapa está sendo puxado.

## Teste: janela de busca de 2,5 m (modo b)
Nos 4 runs de 07/12, 11 a 15% dos vínculos entre as trajetórias 1 e 0 discordavam da pose em mais de 3 m. Eles formam dois grupos: ~3,5–4,7 m e ~7,3–8,7 m, ou seja, um e dois espaçamentos de cone (casamento deslocado). Todos vieram da busca local, com janela de 7 m (padrão) e `min_score` 0,80. Quase nenhum virou salto: só o pico da volta 17 do modo b no bag 2. Nas voltas 1 a 3, o maior fechamento correto corrigiu 0,97 m.

O `fsds_cartographer_janela25.lua` é uma cópia do lua de mapeamento `src/slam/config/fsds_cartographer.lua` com uma única linha nova: `POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 2.5`. Só vale no modo b, em que o POSE_GRAPH inteiro vem do lua de mapeamento. A janela vale desde a volta 1.
```bash
./rodar_replay_localizacao.sh --modo b --lua fsds_cartographer_janela25.lua ../runs/20261107_145701/bag
./rodar_replay_localizacao.sh --modo b --lua fsds_cartographer_janela25.lua ../runs/20261122_100543/bag
python3 replay/compare_v2.py <run> <fase_b_v1> <bag>      # contra a v1
python3 replay/compare_runs.py <run_b_atual> <run>     # voltas 1-17 contra o modo b de 07/12
python3 replay/vinculos_v2.py --lim 1.0 <run_b_atual> <run>   # vínculos > 1 m antes e depois
```
O run sai em `runs/v2_b_<run_id>_<ts>_fsds_cartographer_janela25/`. Para aceitar:
- nenhuma volta de 1 a 17 piora mais de 0,5 m na mediana, contra o run b de 07/12 e contra a v1;
- nenhum grupo novo de vínculos entre 1 e 3,5 m (`vinculos_v2.py --lim 1.0`, contra o run b de 07/12, que tinha ~20 a 30 por run nessa faixa) e nenhum lote com salto. Com a janela de 2,5 m (±2,5 m em x e y, até ~3,5 m na diagonal), um vínculo acima de 3 m quase não tem como aparecer, então "vínculos > 3 m perto de 0" passaria por construção;
- os vínculos corretos (≤ 1 m) caem no máximo ~20%;
- não aparecem mais ALERTAs de p95;
- a volta 17 do bag 2 fica sem o pico.

**Pendência antes do carro real:** medir a recuperação de uma pose inicial errada em mais de 2,5 m. No modo a, bag 1, a pose inicial ficou ~3,5 m errada e foi corrigida por vínculos corretos de 3,5 a 3,9 m, que a janela de 2,5 m não acharia mais. A correção ficaria para a busca global, que só entra depois de 10 s sem vínculo entre as trajetórias e com `global_sampling_ratio` de 0,003. O teste é um run com a pose inicial deslocada de propósito em ~3 m, o que exige um parâmetro de teste no `troca_v2.py`.

## Ao vivo (`rodar_simulacao.sh`, modo b, janela de 2,5 m), 07/12
O `rodar_simulacao.sh` (com a opção `--localizacao` até 10/12; desde a Fase 6 sempre, e a opção dá erro):
- sobe o Cartographer com `fsds_cartographer_janela25.lua`, lendo `/v2/*`;
- sobe o `troca_v2.py` com `modo:=b ao_vivo:=true troca_max_s:=1.0 esperar_voltas_carnode:=3` (0 com `--no-car`);
- sobe um vigia.

Até 10/12, sem a flag o script fazia o mesmo que antes (Cartographer com `fsds_cartographer.lua`, lendo `/mapping/*`). CarNode, core.py, loop_monitor e os lua não mudam. O bag grava os mesmos tópicos (`/mapping/*`), então o run pode ser repetido com o `rodar_replay_localizacao.sh`.

Os parâmetros novos têm padrão desligado, então o replay se comporta como antes:
- `ao_vivo` (False). Só no modo b.
  - Antes de fechar a porta, confere se os serviços estão prontos.
  - Falha **antes** de o finish ser aceito, incluindo estouro do orçamento:
    - se a trajetória 0 continua ACTIVE, reabre a porta com o que ficou retido, em ordem e no ritmo de `PACE_S`. O evento é `troca_abortada_segue_mapeando`, a sentinela é `V2_ABORTADA`, e o run segue mapeando como sem a flag, sem nova tentativa;
    - depois disso, consulta `/get_trajectory_states` por mais `ABORT_CONFIRM_S` = 3 s. Se a 0 deixar de ser ACTIVE (um finish atrasado foi processado) ou se o Cartographer não responder, chama `fail()`.
  - Falha **depois** do finish: `fail()` grava `V2_ERROR` e o nó sai.
  - Erros do `run_ready` e do acompanhamento viram `aviso` (`V2_AVISO`), sem derrubar a porta.
  - Se o executor parar por exceção, vira `V2_ERROR`.
- `esperar_voltas_carnode` (0): a busca pela reta só começa depois de N mensagens em `/mapping/lap_closed`. O CarNode publica uma por volta, inclusive a 1, e congela o mapa ao fechar a 3ª. Nos runs ao vivo de 07/11 e 22/11, o congelamento caiu 0,5 s antes e 0,1 s **depois** da troca do replay. Uma troca antes do congelamento deixaria detecções das voltas 1–3 além do último nó da trajetória 0, e o `pose_at` do reproject as fixaria nesse nó.
- `troca_max_s` (0 = desligado): orçamento contado do fechamento da porta. Cada passo usa esse valor como prazo no lugar de 20 s. No replay a troca levou 0,10–0,16 s. No aborto, a drenagem do que ficou retido soma ~5 ms por mensagem.

**Vigia (`rodar_simulacao.sh`):** a cada 0,2 s olha se existe `V2_ERROR` ou se o `troca_v2.py` morreu (sem a porta, o Cartographer fica sem dados). Nesses casos:
- imprime `ERRO A10:` com a mensagem;
- manda SIGINT ao CarNode, cujo `finally` aplica `brake=1.0`;
- o resto do pipeline e o bag continuam.

`V2_ABORTADA` só gera um aviso. No encerramento, o `cleanup` cria `BAG_ENDED` e espera até 5 s pelo `FINAL_DONE`, a consulta final do deslocamento da trajetória 0.

**Relógio:** ao vivo, ninguém usa `use_sim_time`. Os carimbos são de parede (bridge e sbg_mock), e a troca decide só por carimbos. O campo `t_sim` dos eventos guarda a hora de parede, comparável ao `t` do `carNode.jsonl`.

Teste com mock (sem FSDS, `ROS_DOMAIN_ID` isolado, 07/12), passou nos 4 cenários:
- troca normal em 0,07–0,11 s;
- finish recusado: `V2_ABORTADA`, e a porta segue repassando;
- finish lento (1,5 s): aborto, e o finish atrasado vira `V2_ERROR`;
- start recusado: `V2_ERROR`.

O caminho do replay (parâmetros padrão) também foi conferido.

**Pendência (resolver antes de outra pista ou do carro real), 08/12:** o reproject forçado do CarNode (commit `5812828`) dispara `reproject_after_freeze_s` = 10 s (parâmetro do CarNode, no `planner_sim.yaml`) depois do congelamento do mapa. Esse prazo foi escolhido para cobrir a troca e a otimização final do finish.
- O prazo conta do congelamento (lap 3 do CarNode), mas a troca espera uma reta.
- Nos runs ao vivo de 07/12 (222014 e 224554), a troca veio 0,7–1,0 s depois do congelamento. Depois da troca, os nós da trajetória 0 andaram no máximo 0,05–0,15 m.
- Numa pista sem reta logo depois da largada, ou com `troca_max_s` grande, a troca pode passar de 10 s. Aí o reproject forçado roda antes do `finish_trajectory`, e a otimização final do finish só chega ao mapa se mover algum nó mais de 0,3 m.
- **Como conferir:** compare o `t` do `map_reprojected` com `motivo=pos_congelamento` (`carNode.jsonl`) com o `finish_ok` do `eventos_v2.jsonl`.
- **Saídas possíveis:** garantir que o prazo seja maior que a espera da reta somada ao `troca_max_s`; ou fazer o CarNode pedir o reproject quando a trajetória 0 parar de crescer.

## Fora do escopo
- Segurar o último `map->odom` durante o buraco do modo (a) ao vivo.
- Watchdog da idade da TF `map` no próprio CarNode: no carro real, ele substitui o vigia do `rodar_simulacao.sh`.
