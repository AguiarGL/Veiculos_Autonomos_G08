# Validação local em 1 de dezembro de 2026

## Ambiente e aquisição

O portátil corre Ubuntu 24.04.5 LTS com Intel Core i7-13620H, 10 núcleos físicos, 16 processadores lógicos, 30 GiB de RAM e cerca de 15 GiB livres na partição do projeto no início. O Docker tinha as imagens `va/g08:latest` e `va/lidar-esquerdo:latest`. A segunda foi usada como base instalada, com ROS 2 Jazzy, LMS1xx e RViz2. O exemplo docente local da aula 11 ainda indicava `ros:jazzy-ros-base` como base provisória e 42 como exemplo de domínio. O domínio utilizado nos testes foi 87, com descoberta local.

O projeto original define a ligação LMS1xx com TCP 2111, `192.168.0.5`, `left_laser` e `/left_laser/laserscan`. O URDF original inclui a junta fixa `base_link → left_laser`. O nó original calcula e publica a distância mínima do scan. O script de aquisição verifica a ligação TCP e o gravador escreve MCAP com `/tf` e `/tf_static`; o RViz inclui o perfil e os referenciais. A amostra do relatório de caracterização e os metadados foram cotejados com os conteúdos originais do MCAP.

## Auditoria do MCAP original

`ros2 bag info` reportou 292,0 MiB de conteúdo e 1365,983029464 s de duração. O período é 30/11/2026, 14:26:50.106602173 a 14:49:36.089631637 UTC. O total de 136 229 mensagens inclui 68 114 LaserScan, 68 114 distâncias mínimas, uma TF estática e zero TF dinâmicas. A leitura de todos os cabeçalhos e payloads com a API de rosbag2 confirmou:

- Frame `left_laser`, 541 raios e 541 intensidades em todos os varrimentos, abertura ±135°, passo angular de 0,5°, `scan_time` de 20 ms e alcance máximo no cabeçalho de 20 m.
- Frequência média de 49,86 Hz pelo cabeçalho. Intervalo mediano de 20,053 ms e máximo de 55,208 ms. Foram encontrados zero cabeçalhos repetidos e zero recuos temporais. Maior desvio entre cabeçalho e registo de 3,453 ms.
- Única TF estática `base_link → left_laser`, com XYZ de (1,8575 / +0,76 / 0,37) m e yaw de +45,0001°. A análise direita usa (1,8575 / −0,76 / 0,37) m e −45° para reproduzir o Windows. A correspondência física do IP permanece por confirmar.
- Os timestamps e os hashes SHA-256 dos payloads dos dois recortes coincidiram com os artefactos de proveniência da cópia Windows. [Auditoria JSON](../resultados/validacao/mcap_original.json)

## Implementação Windows e paridade

`importacao_dados.py`, `referenciais.py` e `visualizacao.py` tratam da leitura, transformação e visualização. `l_shape_fitting.py` e `classificacao_obstaculos.py` são experiências de fitting e classificação estática. `deteccao_dinamica.py` usa passo 2. `deteccao_dinamica_final.py` usa passo 3 e remoção RANSAC por índices. A versão de tracking mais completa na raiz é `deteccao_dinamica_tracking.py`, que acrescenta IDs, histórico, velocidade aparente, CSV e MP4. A exportação histórica selecionada usou passo 1, 997 varrimentos por intervalo. Os programas `analysis_results.py` e `comparacao_filtro.py` complementam a análise. A pasta de backups guarda versões intermédias. Há também protótipos MATLAB e a pasta modular `Projeto_LiDAR_ROS2`, que já separava o núcleo, as mensagens e os nós e acrescentava um filtro de isolamento de 0,18 m. Essa pasta usava a TF esquerda gravada. O projeto Ubuntu reaproveita a estrutura e usa a geometria direita, com o filtro de isolamento desativado por predefinição para comparar com o tracking original.

O varrimento estático tem índice global 41310 a partir de 1. Obteve-se 1 possível muro, 2 possíveis carros, 5 outros obstáculos e 0 edifícios. As medidas coincidiram ao centímetro com a referência.

| Possível carro | Comprimento aparente | Largura aparente | Distância ao `base_link` |
|---|---:|---:|---:|
| 1 | 2,98 m | 1,49 m | 13,52 m |
| 2 | 4,96 m | 0,92 m | 8,04 m |

| Intervalo UTC | Varrimentos | Observações de possíveis carros | IDs | Scans com carros | Mesmas contagens por classe que Windows |
|---|---:|---:|---:|---:|---:|
| 14:39:44.710–14:40:04.710 | 997 | 844 | 106 | 60,78% | 975/997 |
| 14:45:42.363–14:46:02.363 | 997 | 1003 | 92 | 74,12% | 970/997 |

Houve concordância em todas as contagens de muros. As diferenças incidiram sobretudo nas classes possíveis carros e outros. Testou-se também uma formulação 2D equivalente da extrínseca, com 984/997 e 963/997 coincidências. A versão final mantém a matriz homogénea de `referenciais.py`, que obtém 1945/1994 coincidências globalmente. A causa exata das diferenças restantes entre os CSV históricos e a nova execução não foi isolada. Os limiares geométricos, as projeções nos extremos de faces e os empates do fitting são sensíveis à implementação numérica. O teste de regressão da otimização SVD confirmou que esta preservou as contagens e as contagens de pontos nos 1994 scans. [Comparação com Windows](../resultados/validacao/comparacao_windows.json)

O tracking guloso foi mantido como predefinição. A associação global e a gulosa tiveram o mesmo número de IDs, observações, lacunas, duração média e P95 do deslocamento associado nos dois intervalos. O teste sintético mostrou um caso ambíguo em que a associação global conservou dois IDs e a gulosa criou um terceiro. A comparação real usa indicadores de continuidade e não permite medir trocas de identidade física. A velocidade usa o tempo de aquisição original no cabeçalho. [Comparação de tracking](../resultados/validacao/comparacao_tracking.json)

## Desempenho

| Amostra | Média | Mediana | P95 | Máximo | Hz de execução com leitura e escrita |
|---|---:|---:|---:|---:|---:|
| Vídeo 1, núcleo em 997 scans | 33,83 ms | 32,91 ms | 45,77 ms | 121,95 ms | 28,58 |
| Vídeo 2, núcleo em 997 scans | 33,65 ms | 34,68 ms | 42,15 ms | 51,38 ms | 28,97 |
| 100 scans distribuídos pelo bag, núcleo | 33,28 ms | 33,26 ms | 47,21 ms | 57,80 ms | — |

Nos 12 varrimentos do ensaio de segmentação, as partições ficaram iguais e a mediana da segmentação por si só passou de 213,91 ms para 4,51 ms. A reutilização dos ajustes SVD reduziu processamento redundante sem alterar as contagens da variante anterior. O ensaio direto de 2 s no ficheiro `.mcap` selecionou 34 de 100 scans, a 16,62 Hz no tempo dos dados, com 66 omissões intencionais. Os dois intervalos finais foram exportados com passo 1, sem omissões. [Benchmark](../resultados/validacao/benchmark.json)

A 50 Hz há cerca de 20 ms entre scans. O custo medido indica que o núcleo completo não sustenta a entrada enfileirada continuamente a essa taxa com passo 1. O replay a 1× com passo 3 passou no intervalo curto e processa cerca de 16,6 Hz. Um processamento integral da gravação é possível offline. O benchmark estima cerca de 38 minutos só para o núcleo, mais a leitura e a escrita. O volume de saída extrapolado da densidade dos JSONL dos vídeos é cerca de 2,3 GB. A gravação completa foi auditada, e a classificação integral foi avaliada por amostragem.

## Testes executados

| Verificação | Evidência |
|---|---|
| Compilação Docker/colcon | Ambos os pacotes, interfaces e executáveis compilados na imagem local Jazzy |
| 11 testes unitários | Scans vazios ou inválidos, filtros, transformação, RANSAC, segmentação, orientação, grelha, associação, expiração e timestamps repetidos ou descontínuos |
| Ciclo normal do Compose | `iniciar`, `replay` e `parar` executados. O nó recebeu e processou 50 scans num replay a 0,3× com passo 1. [Log](../resultados/validacao/compose_smoke.log) |
| ROS a 0,5× com passo 3 | 199 entradas, 67 resultados, 132 omissões intencionais e 0 perdas, com 67 perfis, marcadores e grelhas |
| ROS a 1× com passo 3 | 220 entradas, 74 resultados, 146 omissões intencionais e 0 perdas, com 74 perfis, marcadores e grelhas. Timestamps, rótulos, trajetórias, TF e transformação verificados. [Relatório](../resultados/teste_ros/verificacao.json) |
| RViz2 | Captura inspecionada com perfil, classes, veículo e rótulo em Xvfb. Subscrição de marcadores confirmada no grafo ROS. [Captura](../resultados/teste_ros/rviz.png) |
| Foxglove | Bridge 3.6.3 ligado a `127.0.0.1:8765`. Handshake `foxglove.sdk.v1` e anúncio dos tópicos confirmados. O cliente desktop e a importação do layout ficam por validar. [Teste WebSocket](../resultados/teste_ros/foxglove_websocket.json) |
| MCAP derivado | Gravação fechada e inspecionada com `ros2 bag info`, com perfil, deteções, marcadores, grelha e TF estática. [Metadados ROS](../resultados/teste_ros/bag_processado_info.txt) |
| Gráficos | Gerados de CSV em PNG e SVG, com estatísticas globais e por ID e comparação dos intervalos. [Comparação](../resultados/graficos/comparacao_intervalos.png) |
| MP4 | Dois vídeos H.264, 1200×900, 25 FPS, 1000 frames e 40,000 s cada. Verificados por `ffprobe`, descodificação integral com FFmpeg e inspeção de fotogramas. [Vídeo 1](../resultados/video_1/video_1.mp4), [Vídeo 2](../resultados/video_2/video_2.mp4) |

A validação física do driver, da montagem e do plano de rede, a imagem base e as convenções comuns, os mapas do trajeto e a qualidade de deteção com anotações ficam pendentes. Os testes não envolveram o ATLASCAR2. Os IDs contabilizam hipóteses de tracking e as trajetórias refletem movimento aparente em `base_link`.
