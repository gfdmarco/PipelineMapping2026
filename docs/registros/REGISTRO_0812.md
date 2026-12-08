> **Nota (Etapa 6, migração de 08/12/2026):** este registro é anterior à migração e não foi reescrito. Os caminhos citados são os do `Mapping2026`. Correspondência com o `mapping_cartographer`:
>
> | Antes | Agora |
> |---|---|
> | `~/Mapping2026/Tests/Tests/run.sh` | `tests/rodar_simulacao.sh` |
> | scripts `.py` de `Tests/Tests/replay/` e das subpastas `duplicados/`, `memoria_cones/`, `localizacao/`, `localizacao_v2/` | `tests/replay/` |
> | `test_*_offline.py`, `_harness.py` | `tests/unitarios/` |
> | `Tests/Tests/sim2d/sim2d.py`, `replay/memoria_cones/sim2d_memoria.py` | `tests/sim2d/` |
> | `Tests/Tests/analysis/` | `tests/analysis/` |
> | `*.patch`, `*_novo.py`, `carNode_orig.py`, `fase_a.sh`, `fase_b.sh`, `lap3_cutover.py`, `dedup_relay.py`, `compare_fase_b.py`, `regressao_bag.py` | não migraram (continuam no `Mapping2026`) |

## Duplicados, trajetória fora do lock e memória de cones (ao vivo e sim2d), 08/12

Três mudanças no `autonomous_vehicle`, todas já no `main`:

| Commit | O que faz | Scripts e testes |
|---|---|---|
| `5812828` | Reproject forçado nas voltas 1–3 e 10 s depois do congelamento | `replay/duplicados/` |
| `2ac34b3` | Trajetória do TRACK calculada fora do lock e da thread do controle | `replay/duplicados/` |
| `9ce0170` | Memória curta de cones na rota local (`local_memory_s` = 5.0 no CarNode) | `replay/memoria_cones/` |

Os dois primeiros entraram pelo PR #1 e o terceiro pelo PR #2. Todos os runs ao vivo abaixo usam `run.sh --localizacao` (A10 v2, modo b).

### Runs de 08/12

| Run | Pista | Código | Voltas | TRACK | Derrubados (referee) | Mapa final: confirmados / duplicados / RMSE |
|---|---|---|---|---|---|---|
| 20261208_121754 | TrainingMap | + `5812828` | 5 | pre_lap1 | 11 | 196 / 0 / 0,152 m |
| 20261208_131458 | TrainingMap | + `2ac34b3` | 5 | pre_lap1 | 14 | 197 / 0 / 0,141 m |
| 20261208_132401 | TrainingMap | + `2ac34b3` | 5 | volta 1 | 7 | 196 / 0 / 0,124 m |
| 20261208_133029 | CompetitionDayMap1 | + `2ac34b3`, sem memória | 2 | nunca | 27 (10 na volta 1) | 118 de 174 / 0 / 0,362 m |
| 20261208_141655 | CompetitionDayMap1 | + `9ce0170` | 5 | pre_lap1 | 8 (0 na volta 1) | 174 de 174 / 0 / 0,083 m |
| 20261208_142237 | TrainingMap | + `9ce0170` | 6 | pre_lap1 | 4 (0 na volta 1) | 196 / 0 / 0,108 m |

- **Métrica do mapa:** a do `refaz_mapa.py --snapshot N`, no último `map_snapshot` do run. Conta só os confirmados, com ICP em dois passos (3,0 m e depois 1,0 m) e pareamento a 1,0 m.
- **Derrubados:** contagem do referee no fim do run. Inclui os cones derrubados depois da última volta, na frenagem.
- **Troca v2:** foi automática nos 5 runs que chegaram à volta 3, sem `V2_ABORTADA` nem `V2_ERROR`. O `finish_ok` veio 0,55–0,81 s depois do congelamento. O 133029 não chegou à volta 3 e não trocou.

### Duplicados no mapa congelado

- **Problema:** em 07/12, o mapa congelado tinha 23 cones duplicados (222014) e 10 (224554), contra 0 no 20261107_145701.
- **Causa confirmada:** as detecções são posicionadas com a TF ao vivo, e o erro só sai num `_reproject`. Depois da troca, a trajetória 0 para e o `_reproject` não dispara mais.
- **Prova offline** (`refaz_mapa.py`, run 20261207_222014, voltas 1–3):

| Mapa | Confirmados | Duplicados | RMSE |
|---|---|---|---|
| Gravado ao vivo (`--check`) | 223 | 23 | 0,323 m |
| Refeito com os nós da trajetória 0, janela de 2,5 m e de 7 m | — | 0 | 0,13 m |
| Controle com `/gt/odom` (`--poses gt`) | 197 | 0 | 0,048 m |

- **Correção (`5812828`):**
  - um `_reproject` forçado ao fechar as voltas 1, 2 e 3, e outro 10 s depois do congelamento;
  - o pedido não se perde se a consulta falhar, vier vazia ou o `_reproject` lançar exceção;
  - detecção depois do último nó usa a TF no carimbo; detecção antes do primeiro nó é ignorada;
  - o evento `map_reprojected` ganhou `motivo`, `duracao_ms`, `n_tf` e `n_ignoradas`.
- **Teste offline:** `test_reproject_offline.py`, 9 casos OK.
- **Ao vivo:** 0 duplicados nos 6 runs com o patch. Nos 5 que chegaram à volta 3, aparecem os 4 motivos (`volta_1..3` e `pos_congelamento`). Não houve `reproject_fail`.
- **Duração dos reprojects:** 39–154 ms.
- **Prazo de 10 s:** o `pos_congelamento` veio 10,0–11,3 s depois do `finish_ok`, então cobriu a troca em todos os runs.

### Trajetória fora do lock

- **Problema (run 121754):** o `_try_build` segurava o `self.lock` por 150–240 ms. Depois de cada `traj_build` de volta em TRACK, o controle ficou de 0,20 a 0,27 s sem comando. O maior intervalo de `ctl` no run foi de 0,31 s, e a direção saltou 0,50 na reprojeção da volta 3.
- **Correção (`2ac34b3`):**
  - o build foi dividido em `prepare_build` (com lock), `compute_build` (sem lock, no cg_slam, com uma instância própria do `GlobalPlanner`) e `apply_build` (com lock, só a troca);
  - em TRACK, o fechamento de volta só registra o pedido, e o worker espera 0,3 s e o reproject pendente;
  - o resultado é descartado e refeito se o mapa ou a volta mudarem durante o cálculo;
  - um `slam_lock` serializa o `_on_trajectory` e o worker;
  - `MultiThreadedExecutor(num_threads=4)`;
  - em EXPLORE e no sim2d nada muda.
- **Testes:**
  - `test_build_offline.py`: 8 casos OK, inclusive `_on_trajectory` e worker em threads diferentes;
  - sim2d com o core antigo e com o novo: 60 de 60 runs idênticos (30 no cenário padrão e 30 no tipo FSDS).
- **Ao vivo:** o critério é nenhum intervalo de `ctl` acima de 0,15 s até 1 s depois de cada `traj_build` em TRACK.

| Run | Maior intervalo depois de um build | Maior intervalo no run |
|---|---|---|
| 121754 (antes) | 0,268 s | 0,307 s |
| 131458 | 0,064 s | 0,132 s |
| 132401 | 0,077 s | 0,147 s |
| 141655 | 0,080 s | 0,136 s |
| 142237 | 0,063 s | 0,108 s |

Nenhum `traj_build_erro`, `traj_build_sem_reproject` ou `traj_build_descartado`.

**Mudança para quem compara runs:** uma volta seguida de reproject agora gera um único `traj_build` (`lapN`), no lugar de `lapN` mais `loop_closure`. O `analyze_runs.py` conta menos builds sem que nada tenha piorado.

### Memória de cones na rota local

- **Problema (run 133029, CompetitionDayMap1):** 59% dos frames da volta 1 tinham até 2 cones a menos de 12 m. O carro derrubou cones num S, o mapa ficou com buraco (118 de 174 cones) e nunca entrou em TRACK.
- **Bags, volta 1, malha aberta** (`avalia_rota_bag.py`, sem → com memória de 5 s):

| | 222014 | 133029 | 141655 |
|---|---|---|---|
| cones a menos de 12 m por frame | 3,07 | 2,32 | 3,23 |
| sem rota (< 3 m, a partir da pose atual) | 8,8% → 5,5% | 13,6% → 12,1% | 4,8% → 2,7% |
| rota vazia | 2,2% → 0 | 6,6% → 0 | 0,3% → 0 |
| desvio a 3–6 m, mediana | 0,147 → 0,067 m | 0,223 → 0,068 m | 0,091 → 0,058 m |
| desvio a 3–6 m, p95 | 0,982 → 0,135 m | 1,015 → 0,383 m | 0,856 → 0,091 m |
| rota fora da pista | 2,8% → 1,1% | 2,2% → 0,4% | 4,4% → 2,7% |

- **Sim2d em malha fechada, 60 sementes** (`--seed 2026`, 3 voltas, `--slam lc --perc-hz 3.5 --ctrl-hz 20 --act-delay 0.15 --plant fsds`):
  - calibração feita sem memória e congelada antes da comparação;
  - A: p = 0,42, o que dá 2,33 cones por frame;
  - B: Beta(mu = 0,40, k = 1,0), o que dá 2,32 cones por frame e 24% dos cones com menos de 3 detecções.

| | A sem | A com | B sem | B só projeção (0,1 s) | B com (5 s) |
|---|---|---|---|---|---|
| derrubados na volta 1 (soma) | 1466 | 31 | 1336 | 179 | 89 |
| % de runs em TRACK | 80% | 100% | 45% | 90% | 82% |
| off_track + stuck | 9 | 0 | 27 | 2 | 6 |

- **Critérios combinados, todos atendidos:**
  - no B, com memória: menos derrubados, mais runs em TRACK e menos falhas;
  - no 133029: o % sem rota e o p95 caem;
  - no 222014: nada piora.
- **Investigação do B: a memória de 5 s não perde para a projeção pura.** Nas 60 sementes, o mem5 ficou abaixo da janela de 0,1 s em TRACK (82% contra 90%) e em falhas (6 contra 2). Com 200 sementes novas (`--seed 2026` → `2027`, mesmos parâmetros), a diferença não se repete:

| B, 200 sementes (`--seed 2027`) | 0,1 s | 5 s |
|---|---|---|
| derrubados na volta 1 (soma) | 560 | 283 |
| % de runs em TRACK | 82,5% | 84,0% |
| off_track + stuck | 13 | 10 |
| runs que falham só nesta janela | 12 | 9 (McNemar p = 0,66) |
| runs em TRACK só nesta janela | 14 | 17 (p = 0,72) |

  - Nas 60 sementes, a diferença também não era significativa: 5 runs falharam só no mem5 e 1 só no 0,1 s (p = 0,22).
  - O mem5 derruba metade dos cones da projeção pura nas duas amostras.
  - **Ressalva:** nas pistas da `--seed 2027`, os mesmos parâmetros dão 2,7 cones por frame, e não 2,3. Esta amostra é um pouco mais fácil que a calibrada.
- **Mecanismo das falhas (o mesmo nas duas janelas):** nos 5 runs reproduzidos que falharam só no mem5, o carro sai por um destes dois caminhos.
  - **Rota curta:** numa curva, o planejador recebe poucos cones, por exemplo um cone ao lado do carro e outros a mais de 12 m. A rota sai com 2 pontos e 0,14–0,70 m nos casos vistos. O controle mira no último ponto e o esterço satura (t040, t041, t051 e t020).
  - **Rota vazia:** o controle mantém o último esterço (`Controller.compute`, `no_path`), com o freio a 0,3. No t019, o carro fica parado assim até o `stuck`.
  - **Frequência nos 200 runs:**
    - rota com menos de 1 m: 0,73% dos frames da volta 1 com 0,1 s e 1,30% com 5 s;
    - sem rota: 3,90% e 0,75%;
    - esterço saturado: 6,6% e 4,1%.
  - A memória troca frames sem rota por frames com rota curta. As duas coisas saturam o esterço, e o saldo é favorável à memória.
- **Ao vivo:**

| | 133029 (sem memória) | 141655 (com) | 142237 (com) |
|---|---|---|---|
| Pista | CompetitionDayMap1 | CompetitionDayMap1 | TrainingMap |
| Volta 1: sem rota / esterço saturado | 6,7% / 14,4% | 0% / 0% | 0% / 0% |
| Derrubados na volta 1 | 10 | 0 | 0 |
| TRACK | nunca | pre_lap1 | pre_lap1 |
| Cones de memória por frame na volta 1 | – | 1,20 | 1,16 |
| `local_memory_reset` | – | 0 | 0 |

  - **Ressalva:** o 141655 teve uma percepção mais densa que o 133029: 3,23 contra 2,32 cones a menos de 12 m por frame, e 24% contra 59% dos frames com até 2. A configuração da ponte era a mesma. Parte da diferença pode ser efeito, porque um carro fora da linha vê menos cones. Por isso, o 141655 não repete a condição difícil do 133029. A melhora em malha aberta no bag 133029 é a evidência mais direta.

### Pendências

- **Memória:**
  - repetir o CompetitionDayMap1 com a percepção esparsa do 133029;
  - o cone ao lado do carro e a mira no último ponto de uma rota curta (`_singleSidePath` e `Controller`) são o caminho comum das falhas no sim2d, com ou sem memória. É um candidato a mudança de abordagem no planejador ou no controle, não a ajuste da memória;
  - o `plan_ms` inclui a memória: não comparar esse campo com runs antigos;
  - sem pose odom no carimbo, o frame entra com a pose atual.
- **Trajetória fora do lock** (revisão de 08/12, não corrigidos no `2ac34b3`):
  - medir o atraso do controle com o `buildTrajectory` real em outra thread (GIL), no PC e na Jetson;
  - uma exceção no `prepare_build` ou no `apply_build` ainda derruba o nó;
  - uma volta nova entre a leitura do pedido e o `prepare_build` gera um build a mais;
  - uma consulta sem resposta deixa o `query_pending` preso para sempre (pré-existente);
  - o `_build_failed` usa a constante `REPROJECT_FAIL_LOG_S`.
- **Reproject:** o prazo de 10 s do `pos_congelamento` conta do congelamento, mas a troca espera uma reta. Conferir em outra pista (ver o README da `localizacao_v2`).
- **Deslocamento da trajetória 0:** no 142237, depois da troca, chegou a 0,31–0,35 m (máximo). Nos outros runs de 08/12 foi de 0,03–0,20 m, e em 07/12 de 0,05–0,15 m. Com o mapa congelado, isso não chega ao mapa de cones.
- **Continuam abertas** (de 07/12): o Ctrl+C perde a consulta final, o aborto deixa ~2,6 s sem pose e falta o watchdog de TF no CarNode.
