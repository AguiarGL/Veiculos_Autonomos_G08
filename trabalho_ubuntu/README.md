# Versão final em Ubuntu

Nesta pasta está a implementação ROS 2 Jazzy. O pacote [`lidar_percecao`](ros2_ws/src/lidar_percecao/) deteta obstáculos, acompanha possíveis carros e publica o resultado. O nó de visualização desenha os marcadores a partir desse resultado. O pacote [`lidar_interfaces`](ros2_ws/src/lidar_interfaces/) define as mensagens.

## Correr a aplicação

Em Ubuntu, com Docker e Docker Compose, abre um terminal nesta pasta. Constrói a imagem, corre os testes unitários e inicia os nós:

```bash
BASE_IMAGE=ros:jazzy-ros-base ./lidar construir
./lidar testar
./lidar iniciar
```

Se já tens a imagem local `va/lidar-esquerdo:latest`, também podes usar `./lidar construir`. Numa sessão gráfica X11, corre `./lidar rviz` noutro terminal nesta pasta. No primeiro terminal, indica a pasta que tem o MCAP original e o `metadata.yaml`:

```bash
export BAG_DIR="/caminho/para/a/pasta/da/gravacao"
./lidar inspecionar
./lidar replay
```

Usa a roda do rato para ajustar o zoom e `F11` para alternar o ecrã inteiro. Fecha o RViz2 e corre `./lidar parar` no fim.

## Exportar resultados

Com `BAG_DIR` definido, podes processar um intervalo, gerar um vídeo e criar gráficos:

```bash
./lidar exportar --intervalo video_1 --nome novo_video_1 --passo 1
./lidar video /resultados/novo_video_1
./lidar graficos /resultados/novo_video_1
```

Os ficheiros aparecem em `resultados/novo_video_1/`. Usa um nome novo em cada execução. O teste de integração pode ser corrido com `./lidar testar-ros /resultados/novo_teste_ros`.

Os parâmetros estão em [`percecao.yaml`](ros2_ws/src/lidar_percecao/config/percecao.yaml). Para os tópicos e o fluxo entre nós, vê a [arquitetura](documentacao/arquitetura.md). Para ver os ficheiros produzidos durante o projeto, abre a [pasta de resultados](resultados/README.md).
