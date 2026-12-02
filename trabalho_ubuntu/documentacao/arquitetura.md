# Arquitetura e contrato de dados

O núcleo em `lidar_percecao.core` recebe um scan e o respetivo timestamp. Aceita qualquer objeto com os campos usados de LaserScan, incluindo objetos desserializados pelo rosbags e mensagens rclpy.

```mermaid
flowchart LR
    Bag["MCAP original (só leitura)"] --> Replay["ros2 bag play"]
    Replay --> Scan["sensor_msgs/LaserScan"]
    Driver["LMS1xx · perfil de aquisição"] -.-> Scan
    Scan --> Node["Nó de perceção"]
    Node --> Core["Núcleo Python"]
    Core --> Node
    Node --> R["Resultado tipado"]
    Node --> T["TF estático e perfil polar"]
    Node --> G["Grelha opcional"]
    R --> V["Nó de visualização"]
    V --> M["MarkerArray"]
    T --> RV["RViz2 / Foxglove"]
    G --> RV
    M --> RV
    R --> Rec["Gravação MCAP derivada"]
    Bag --> O["Exportador direto"]
    O --> Core
    Core --> O
    O --> J["JSONL e CSV"]
    J --> P["MP4, PNG, SVG e estatísticas"]
```

```mermaid
flowchart TD
    Scan["LaserScan"] --> Preparar["Validar alcance e converter para XY do sensor"]
    Preparar --> Ransac["RANSAC e remoção de muros por índices"]
    Ransac --> Seg["Segmentação adaptativa de alcance"]
    Seg --> L["Reunir faces e ajustar retângulos"]
    L --> C["Classificar por dimensões e faces suportadas"]
    Preparar --> Polar["Perfil polar e ray casting"]
    L --> Geo["Coordenadas em base_link"]
    Geo --> C
    C --> Tracker["Associar centros e calcular velocidade pelo header"]
    Tracker --> R["Objetos e tracks"]
```

## Interfaces ROS

| Tópico predefinido | Tipo | Contrato |
|---|---|---|
| `/left_laser/laserscan` | `sensor_msgs/msg/LaserScan` | Entrada de replay gravada. Frames aceites `left_laser` e `right_laser`. QoS best effort por predefinição, reliable configurável |
| `/lidar_percecao/resultados` | `lidar_interfaces/msg/Resultado` | Header original em `base_link`, contagens, pontos válidos, geometria e tracks. QoS reliable |
| `/lidar_percecao/perfil` | `sensor_msgs/msg/LaserScan` | Raio, tempo, alcance e intensidades da mensagem recebida, com `frame_id=right_laser` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Um TF `base_link → right_laser`, gerado da mesma configuração usada no cálculo, reliable e transient local |
| `/lidar_percecao/marcadores` | `visualization_msgs/msg/MarkerArray` | Pontos, contornos, IDs, trajetórias, representação ilustrativa do veículo e legenda de contagem, reliable e transient local |
| `/lidar_percecao/grelha` | `nav_msgs/msg/OccupancyGrid` | Saída opcional, por scan em `base_link`. Células `-1` desconhecidas, `0` livres observadas, `100` ocupadas |

O replay publica só LaserScan. O nó relabela o perfil polar e publica o TF da geometria direita. No resultado, os pontos já foram transformados e usam `base_link`. Para integrar a junta do URDF comum, coloca `publicar_tf: false` e mantém a mesma extrínseca nos dois ficheiros. Usa a configuração de tópicos e frames do grupo na integração final.

A grelha segue raios com retorno finito e inclui a extremidade ocupada, que prevalece sobre células livres. Zonas ocluídas, fora do campo observado ou sem retorno utilizável ficam desconhecidas. A ocupação é instantânea, no plano do sensor. A classificação de movimento estático/dinâmico exige compensação de movimento próprio ou outra evidência temporal. A deteção mantém o mesmo contrato quando a entrada vem de replay, driver ou outro publicador ROS.

## Ficheiros

Cada linha de `deteccoes.csv` representa um varrimento processado. `pontos_antes` é o número de retornos válidos. `pontos_depois` é o número que entra na classificação após o filtro opcional. `pontos_sem_classe` cobre os retornos válidos sem classe, incluindo os que o filtro de isolamento retirou. `processamento_ms` mede o núcleo e a preparação do resultado em memória.

Cada linha de `tracking.csv` é uma observação de um possível carro. Coordenadas, comprimento, largura e distância usam metros. Orientação usa radianos. Velocidade usa m/s. Um track pode estar `novo`, `seguido` ou `reassociado`. O CSV deixa a velocidade indisponível em branco, JSONL usa `null` e ROS usa `NaN` com `velocidade_valida=false`. A velocidade resulta do deslocamento aparente entre observações e do intervalo no header com precisão em nanossegundos.

Num timestamp repetido, a observação pode manter o ID e não tem velocidade. Um recuo temporal ou salto maior que o limite configurado inicia novas associações com IDs novos. A diferença superior a cinco varrimentos efetivamente processados expira um track sem observação. Histórico e IDs são locais à execução.

`resultados.jsonl` contém um resultado completo por varrimento. `metadados.json` regista o intervalo, o hash dos payloads, a geometria, as contagens e a medição de latência. `analysis_results.py` lê apenas CSV e os metadados opcionais.
