# Contrato entre aplicações

## Entrada

`/left_laser/laserscan`, `sensor_msgs/msg/LaserScan`, frame `left_laser`. O nó de perceção usa QoS sensor data (best effort, volatile), compatível com publicação best effort e reliable. Um sensor com outro frame é rejeitado em vez de ser transformado silenciosamente com parâmetros errados.

## Resultado

`/lidar_percecao/resultados`, `lidar_interfaces/msg/Resultado`, QoS reliable/volatile, depth 100.

Header conserva o instante original do LaserScan e identifica `base_link`. Inclui número sequencial do scan, tempo relativo, duração do cálculo, contagens por classe, pontos antes/depois da filtragem, nuvem filtrada em coordenadas do carro e listas de objetos e tracks. Cada objeto inclui classe, geometria e ID (-1 quando não é um veículo acompanhado). Cada track contém ID, centro, dimensões, distância, histórico e velocidade aparente; `velocidade_valida=false` na primeira observação. Publica-se também um resultado quando não há objetos.

As mensagens são definidas no pacote `lidar_interfaces`; outros grupos podem depender desse pacote sem importar a interface gráfica ou o motor de deteção. Confirmar o registo destes nomes e mensagens no repositório comum do professor antes de integrar com os restantes grupos.

## Visualização

`/lidar_percecao/marcadores`, `visualization_msgs/msg/MarkerArray`, reliable/transient_local. O nó de visualização só subscreve os resultados. Publica pontos por classe, contornos, rótulos e trajetórias; RViz não executa classificação. DELETEALL remove objetos antigos em cada resultado.

## Replay sem perda de varrimentos

O reprodutor aguarda o nó de perceção e três subscritores dos resultados: reprodutor (confirmação), visualização e verificador. Publica um scan de cada vez com header original. Se o motor deixar de responder, falha por timeout; não salta scans nem altera os seus tempos. A cadência de publicação depende do custo do cálculo e não corresponde ao tempo real.

Para usar o reprodutor sem verificador, definir `min_result_subscribers:=2`. O LiDAR real não usa esta confirmação e deve ser avaliado quanto a perdas/desempenho separadamente.

## Persistência offline

`resultados.jsonl` é o contrato em ficheiro: um resultado completo por varrimento. A aplicação de visualização pode funcionar sem os MCAP, sem o driver e sem importar o motor. CSV resume cada scan e cada observação atual de tracking. Nenhuma observação é inventada para tracks temporariamente perdidos.
