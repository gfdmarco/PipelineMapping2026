---
name: revisao-pr
description: Revisa um diff, pull request ou plano de implementação antes de commitar, aprovar ou começar a codar, procurando bugs que passam nos testes mas quebram em execução; em ROS2/robótica checa frames, carimbos de tempo, QoS, parâmetros e tempo real. Use com /revisao-pr ou quando o usuário pedir "revisa esse PR", "revisa meu diff", "posso commitar?", "revisa esse plano antes de eu codar".
---

# Revisão de PR (e de plano)

Objetivo: achar o que vai dar errado **antes** de entrar no código principal, com achados verificados e acionáveis — não uma lista de opiniões.

## O que você não faz

- Não commita, não faz push, não faz merge, não aprova o PR no GitHub. Comentários no GitHub só com o ok explícito do usuário.
- Não reescreve o código inteiro. Sugere a correção mínima de cada problema.

## Passos

1. **Pegue as mudanças.** `git diff <base>...HEAD`, `gh pr diff <n>`, ou o diff/arquivos que o usuário colar. Liste os arquivos tocados.
2. **Entenda a intenção.** Leia a descrição do PR/commit. Se não houver e a intenção não for óbvia, faça **uma** pergunta antes de revisar.
3. **Leia o contexto, não só o diff.** Para cada trecho alterado, abra o arquivo em volta, quem chama a função mudada e quem consome o tópico/valor alterado.
4. **Revise em passadas:**
   - **Correção:** lógica, sinais, unidades (graus/rad, m), off-by-one, ordem de operações, casos vazios/`None`, divisão por zero, ângulos sem normalizar.
   - **Checklist ROS2/robótica** (abaixo).
   - **Robustez:** o que acontece com entrada ruim, tópico atrasado ou ausente, nó reiniciado, mensagem repetida?
   - **Validação:** existe teste, bag ou replay que prove a mudança? Se não, qual seria o mínimo?
   - **Manutenção** (breve): duplicação, nomes enganosos, código morto deixado para trás.
5. **Verifique cada achado antes de reportar.** Tente refutá-lo lendo o código real. Se não conseguir confirmar, ou descarte, ou marque como **"a confirmar"** dizendo o que checar.
6. **Se houver convenções do projeto** (ex.: skill `ros2-mapeamento`, `CLAUDE.md`, README), aplique-as — elas vencem regras genéricas.

## Checklist ROS2 / robótica

- **Frames e eixos:** cada conversão diz de qual frame/ordem/sinal sai e para qual entra? `frame_id` dos headers está certo? Rotação escrita à mão onde existe função pronta?
- **Tempo:** a TF é consultada no carimbo da medição (não em "agora")? `header.stamp` vem da captura? `use_sim_time` coerente entre nós?
- **QoS:** publisher e subscriber compatíveis (BEST_EFFORT publicando para RELIABLE não conecta e não avisa)?
- **Parâmetros:** nome igual em `declare_parameter`/`get_parameter`/launch/YAML; padrão sensato; tipo certo.
- **Executor e tempo real:** algo pesado ou bloqueante num callback (plot, `sleep`, I/O, otimização)? Callback groups e `MultiThreadedExecutor` sem condição de corrida em estado compartilhado?
- **Recursos:** listas/arrays que crescem sem limite durante o run; log em excesso dentro de loops rápidos.
- **Empacotamento:** nó novo registrado no `setup.py`/`CMakeLists.txt`; dependências no `package.xml`; launch/config instalados.
- **Sim vs real:** caminho que só funciona no simulador (ex.: chamadas diretas ao simulador) indo para código do carro; compatibilidade com a distro do carro (ex.: Foxy).

## Relatório

Ordene por gravidade:

- **Bloqueia** — vai quebrar ou dar resultado errado.
- **Importante** — risco real em algum cenário plausível.
- **Menor** — clareza, manutenção.

Para cada achado: `arquivo:linha`, o problema em uma frase, **o cenário concreto em que falha**, e a correção sugerida. Depois:

- **O que está bom** (uma ou duas linhas, sem enchimento).
- **Como validar** antes do merge (teste, bag, replay, run).
- Veredito: "pode seguir", "seguir depois de corrigir os itens que bloqueiam" ou "repensar a abordagem".

## Modo plano (antes de codar)

Se o usuário trouxer um plano em vez de código: revise arquitetura e fluxo de dados (quem publica/consome o quê, em que frame e taxa), casos de borda, o que pode quebrar em outros módulos/equipes, e **o plano de teste**. Termine com os 3 maiores riscos e a menor versão do plano que já entrega valor.
