# Interface Percepção → Mapeamento: cones

Contrato decidido na ata de 12/11. O `frame_id` e a tabela de cores foram fechados em
08/12. Implementado pela Etapa 5 e aplicado no CarNode (PR #3).

## Contrato

| item | valor |
|---|---|
| tipo | `geometry_msgs/PoseArray` |
| tópico | `/lidar_node/final_array` (no CarNode: `cones_topic:=/lidar_node/final_array`; o padrão `/lidar_node/cones` é o do FSDS) |
| `header.frame_id` | carro: `zed_link`; FSDS: `base_link` (ver "Frame dos cones") |
| `header.stamp` | instante da **captura** do sensor, não o do envio |
| `poses[i].position.x` | frente (m) |
| `poses[i].position.y` | **esquerda** (m), REP-103 |
| `poses[i].position.z` | cor: `0` azul, `1` amarelo, `2` laranja grande, `3` laranja pequeno |
| `poses[i].orientation` | ignorada |
| sem cones | publica a mensagem com `poses` **vazio** (não deixa de publicar) |
| QoS | `qos_profile_sensor_data`: BEST_EFFORT, VOLATILE, KEEP_LAST |
| frequência | 10 Hz |

A tabela de cores é a do modelo da Percepção: azul = `0` (confirmado pela Percepção em
08/12), `1` amarelo, `2` laranja grande, `3` laranja pequeno. O FSDS usa a mesma tabela.

## Frame dos cones (decidido em 08/12)

- **Carro:** `frame_id = zed_link`, com origem na lente esquerda da ZED, **x frente,
  y esquerda** (não o eixo óptico da câmera) e z = cor.
- **FSDS:** continua `base_link`.
- **Quem converte é o Mapeamento:** o CarNode leva os cones para o `base_link` pela TF
  estática `base_link → zed_link`, consultada no horário do carimbo. Isso já existe no
  `_cb_cones_pa` e a Etapa 5 não mexeu aí. Exemplo testado: com a TF de 1,0 m à frente e
  0,1 m à esquerda, o cone (5, 0) no `zed_link` sai em (6, 0,1) no `base_link`.
- **A TF entra no launch do carro.** A medida da posição da ZED fica pendente para 2027.
- **Sem a TF, os cones são ignorados** e sai o evento `cones_tf_fail` (no máximo 1 a cada
  2 s). Como o `process()` não é chamado, o watchdog para de receber os cones e **o carro
  freia** depois de `cones_timeout_s` (0,5 s; 2 s no TRACK).
- A conversão usa só o yaw e a translação x/y da TF: pitch e roll são ignorados. Se a ZED
  for montada inclinada, a Percepção tem que entregar x, y já no plano horizontal do
  `zed_link`.

## Como o CarNode trata a entrada

- Assina com `qos_profile_sensor_data`. Uma assinatura BEST_EFFORT recebe tanto o publicador
  best_effort da Percepção quanto o reliable do bridge do FSDS.
- Cone com NaN ou ±inf em x, y ou z: **descartado** antes de qualquer arredondamento.
- Cor = `z` arredondado ao inteiro mais próximo. O cone é **descartado** se a cor sair de
  {0, 1, 2, 3} ou se `z` estiver a mais de 0,05 de um inteiro (|z − rint(z)| > 0,05,
  parâmetro `cones_class_tol` do CarNode). Assim, z = 0,98 vira amarelo, mas 0,9, 0,49 e 2,9 são descartados.
  A tolerância de 0,05 deixa folga para o erro de ponto flutuante: com 0,1, o 0,9 ficava e o
  1,1 saía. Motivo da regra: se a Percepção publicar no eixo óptico por engano, z é uma
  distância, e 2,9 m viraria laranja. A regra só pega parte desses casos: uma distância
  como 2,03 m ainda passaria como laranja. A proteção de verdade é o contrato. Os descartes (não finito e cor) são contados na telemetria.
- Mensagem vazia (ou com todos os cones descartados) conta como "não há cones" e mantém o
  watchdog vivo (o carro não freia por falta de percepção).
- `stamp` = 0: usa a hora de chegada e registra `cones_no_stamp` (modo degradado).
- `frame_id` diferente de `base_link` (no carro, `zed_link`): converte pela TF no horário do
  carimbo (ver "Frame dos cones").

### Telemetria (`carNode.jsonl`, evento `cones_contrato`, a cada 5 s e no fim do run com `final: true`)

`n_msgs`, `n_vazias`, `n_nao_finito`, `n_cor_invalida` (da janela) e `total_nao_finito`,
`total_cor_invalida` (do run). Também a idade = chegada − carimbo: `idade_med_s`,
`idade_max_s`, `idade_min_s`, `n_idade_neg`, `n_idade_gt_0_5`.
Como ler a idade:
- **Esperada:** o tempo de processamento da Percepção (captura → publicação) mais o
  transporte. No FSDS (bag 20261208_142237), a mediana é 0,135 s e o máximo 0,257 s, sem
  nenhum descarte.
- **Acima de 0,5 s** (aviso no log): atraso no pipeline ou relógios Jetson/PC fora de
  sincronia. O atraso pode ser do próprio CarNode: a "chegada" é lida quando o callback
  roda, não quando o DDS entrega. O callback divide o grupo padrão do executor com o
  controle do TRACK (20 Hz), o watchdog e as publicações, e o `process()` disputa o lock
  com o reproject. Se o executor estiver ocupado (na Jetson, por exemplo), a idade cresce
  sem nada errado na Percepção. Antes de culpar a Percepção, veja se há `cones_stale` ou
  reprojects longos (`map_reprojected.duracao_ms`) no mesmo horário.
- **Negativa** (aviso no log): carimbo no futuro, quase sempre relógios fora de sincronia.
- **Perto de 0:** sinal de que o carimbo é o do **envio**, não o da captura, porque só sobra
  o transporte. **Esse caso não gera aviso no log**: é preciso olhar `idade_med_s` no
  `cones_contrato` e compará-la com o tempo de processamento da Percepção.

## Obsoleto

**`std_msgs/Float32MultiArray` (`cones_msg:=array`)**: triplas achatadas
`[lateral (+DIREITA), frente, classe]`, sem carimbo. **Removido do CarNode na Fase 6**
(junto com o parâmetro `cones_msg` e o `use_internal_perception`): o CarNode só assina
`PoseArray`. O `/lidar_node/final_array` da Jetson ainda publica nesse formato: até a
Percepção trocar o tipo no mesmo nome de tópico, nada chega ao CarNode no carro e o
watchdog freia.

## Pendente

- O `frame_id` do contrato é `zed_link` (08/12). Pendente: a Percepção passar a publicar com esse nome; hoje ela acha que sai `laser_link`.
- **Medida da TF estática `base_link → zed_link`** no carro (posição da lente esquerda da
  ZED) e sua inclusão no launch do carro: 2027.

Resolvido em 08/12: origem das posições (`zed_link`, convertido pelo Mapeamento) e
`blue_class_id` = 0 (Percepção).

## Validação (FSDS)

Rodar `tests/rodar_simulacao.sh` e conferir:
- mapa da volta 5 com até 2 duplicados e RMSE de até 0,20 m
  (`tests/replay/refaz_mapa.py --snapshot 5 --live <run>`);
- `total_nao_finito` = `total_cor_invalida` = 0 no último `cones_contrato`;
- nenhum aviso de idade no `carnode.log`.

Teste offline: `tests/unitarios/test_contrato_offline.py --alvo novo` (o `carNode.py` do pacote).
Foxy e Humble: só usa `rclpy.qos.qos_profile_sensor_data`, `Time.from_msg` e `logger.warning`,
que existem nas duas. Testado só no Humble.
