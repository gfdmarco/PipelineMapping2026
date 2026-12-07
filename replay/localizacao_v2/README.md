# A10 v2: troca automática para localização pura numa execução só (replay)

A v1 (`../localizacao/`) usou duas execuções: a Fase A pausava o bag no fim da volta 3, detectado pelo GT, e a Fase B recomeçava com `--start-offset`. Ao vivo não dá para pausar o bag, e não existe GT. A v2 faz a troca **com o bag tocando sem parar** e decide **só com a pose do próprio Cartographer**. O GT é usado apenas pelo `compare_v2.py`, para medir.

Nada fora desta pasta é alterado. Da v1 são reaproveitados, sem edição: `fsds_cartographer_localization.lua`, `static_tf_replay.py` e as funções de pose do `fase_b_start.py`. Também se reaproveita o `../compare_runs.py`.

| Arquivo | O que faz |
|---|---|
| `troca_v2.py` | Porta de nuvens e odometria, detecção do fim da volta 3 e da reta, sequência de troca, acompanhamento da trajetória 0 |
| `svc_util_mt.py` | Esperas de serviço/condição com 20 s e erro claro, para uso fora do executor |
| `replay_v2.sh` | Sobe tudo, reinicia o Cartographer no modo (a) e encerra tudo em qualquer saída |
| `compare_v2.py` | Voltas 4–17 contra a v1; métricas da troca |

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
```bash
cd ~/Mapping2026/Tests/Tests/replay/localizacao_v2
./replay_v2.sh --modo b ~/Mapping2026/runs/20261107_145701/bag
./replay_v2.sh --modo a ~/Mapping2026/runs/20261107_145701/bag
./replay_v2.sh --modo b ~/Mapping2026/runs/20261122_100543/bag
./replay_v2.sh --modo a ~/Mapping2026/runs/20261122_100543/bag
```
Cada execução cria `~/Mapping2026/runs/v2_<modo>_<run_id>_<ts>/` com:
- `eventos_v2.jsonl`: cada passo, com `t_sim` e `t_wall`;
- `loopMonitor.jsonl`;
- `v2_tf/`: bag com `/tf` e `/tracked_pose`;
- `mapa_v2.pbstream` (modo a);
- os `.log` de cada nó e as sentinelas.

O RViz é opcional (`../fsds_replay.rviz`, com `use_sim_time:=true`).

Todas as esperas têm 20 s e mensagem clara. Qualquer saída, inclusive Ctrl+C e erro, encerra **todos** os processos, inclusive o `ros2 bag play`: primeiro SIGINT, depois até 20 s de espera, depois SIGKILL, com aviso de quem precisou de KILL e uma conferência final.

## Comparar
```bash
python3 compare_v2.py ~/Mapping2026/runs/v2_<modo>_20261107_145701_<ts> \
    ~/Mapping2026/runs/fase_b_20261107_145701_20261122_014626 ~/Mapping2026/runs/20261107_145701/bag
python3 compare_v2.py ~/Mapping2026/runs/v2_<modo>_20261122_100543_<ts> \
    ~/Mapping2026/runs/fase_b_20261122_100543 ~/Mapping2026/runs/20261122_100543/bag
```
1. **Voltas 4–17:** `err_map` mediana e p95, v2 contra a Fase B da v1. PASSA se |Δ mediana| ≤ 0,5 m em todas as voltas. Aparece ALERTA se o p95 piorar mais de 0,5 m.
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

## Fora do escopo
- Segurar o último `map->odom` durante o buraco do modo (a) ao vivo.
- Portar para o pipeline: só depois de passar nos 2 bags.
