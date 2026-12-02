# Resultados em Ubuntu

- [`video_1/`](video_1/) e [`video_2/`](video_2/) têm o vídeo, os gráficos e as exportações dos dois intervalos de 20 segundos.
- [`graficos/`](graficos/) reúne a comparação dos intervalos.
- [`validacao/`](validacao/) guarda a auditoria do MCAP, os tempos medidos e o teste de um varrimento isolado.
- [`teste_ros/`](teste_ros/) contém o ensaio ROS 2, com uma captura do RViz2, o ficheiro `verificacao.json` e um MCAP processado.
- [`teste_rviz_ecrã_inteiro_final/`](teste_rviz_ecrã_inteiro_final/) guarda a vista final. [`teste_rviz_pontos_maiores/`](teste_rviz_pontos_maiores/) é uma experiência anterior de visualização.

Em cada intervalo, `deteccoes.csv` resume os varrimentos, `tracking.csv` lista as observações de possíveis carros e `resultados.jsonl` guarda os pontos, objetos e trajetórias usados para desenhar o vídeo.

A [nota de validação](../documentacao/validacao.md) explica como os resultados foram obtidos.
