# Perceção LiDAR 2D no ATLASCAR2

Projeto de Veículos Autónomos · Universidade de Aveiro · Grupo 08

O sensor SICK LMS151 mede distâncias à volta do veículo. O programa usa os pontos de cada varrimento para identificar possíveis muros, edifícios e carros. Estima as dimensões e a distância dos obstáculos, acompanha possíveis carros entre varrimentos e desenha o resultado no RViz2.

## Onde está cada parte

| Pasta | Conteúdo |
|---|---|
| [`aquisicao/`](aquisicao/README.md) | Configuração do sensor, scripts de gravação e metadados das sessões. |
| [`trabalho_ubuntu/`](trabalho_ubuntu/README.md) | Versão final em ROS 2 Jazzy, executada com Docker. |
| [`trabalho_windows/`](trabalho_windows/README.md) | Experiências em Python e MATLAB, protótipo e resultados usados como referência. |
| [`relatorio/`](relatorio/README.md) | PDF do projeto e materiais da versão anterior. |

## Por onde começar

- Para **ver o resultado**, abre o [vídeo 1](trabalho_ubuntu/resultados/video_1/video_1.mp4), o [vídeo 2](trabalho_ubuntu/resultados/video_2/video_2.mp4) ou o [PDF](relatorio/Relatorio_VA_Overleaf.pdf).
- Para **correr a aplicação**, segue o [guia de Ubuntu](trabalho_ubuntu/README.md). O replay precisa da pasta da gravação original, com o ficheiro MCAP e o respetivo `metadata.yaml`.
- Para **consultar os testes**, vê os [resultados](trabalho_ubuntu/resultados/README.md) e a [nota de validação](trabalho_ubuntu/documentacao/validacao.md).

As classes são estimadas pela forma dos pontos. As velocidades dos possíveis carros são aparentes e referidas ao veículo. Os créditos do código reutilizado estão em [THIRD_PARTY.md](trabalho_ubuntu/THIRD_PARTY.md).
