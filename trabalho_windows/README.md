# Desenvolvimento em Windows

Aqui estão as primeiras experiências em Python e MATLAB e a versão usada para comparar com Ubuntu.

- `importacao_dados`, `referenciais` e `visualizacao` tratam da leitura, das coordenadas e do desenho dos pontos.
- [`deteccao_dinamica_tracking.py`](deteccao_dinamica_tracking.py) deteta obstáculos, acompanha possíveis carros e exporta vídeos e CSV. Os outros scripts de deteção registam etapas anteriores.
- [`Projeto_LiDAR_ROS2/`](Projeto_LiDAR_ROS2/README.md) é o protótipo que separa análise e visualização. O guia explica como correr o processamento em Windows.
- [`resultados/`](resultados/README.md) guarda as exportações. `backups/` contém versões de trabalho e `algoritmos_externos/` reúne código e dados de apoio. A licença do [PythonRobotics](algoritmos_externos/PythonRobotics-master/LICENSE) acompanha os ficheiros.
- [`lidar_esquerdo/`](lidar_esquerdo/) é a configuração guardada no trabalho Windows. A configuração da recolha original está na [pasta de aquisição](../aquisicao/README.md).
