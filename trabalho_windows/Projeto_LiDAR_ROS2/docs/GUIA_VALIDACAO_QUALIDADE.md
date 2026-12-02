# Validação de deteção e tracking

Os testes automáticos verificam integridade, coordenadas, contagens e funcionamento do software. Não demonstram que os objetos classificados são carros ou muros reais.

Para avaliar a qualidade, selecionar varrimentos de ambos os intervalos antes de observar os resultados, incluindo instantes sem carros, e usar evidência independente quando disponível (fotografia/câmara ou anotação manual justificada). Preencher VALIDACAO_QUALIDADE.csv, mantendo o timestamp original, as falhas e os falsos positivos.

Só calcular precisão e recall quando existir anotação de referência e uma regra explícita de correspondência entre objetos. Não usar o número de IDs como número de veículos reais. Para tracking, verificar mudanças de ID, perdas e associações incorretas em trajetórias selecionadas.

O filtro reforçado precisa de ser comparado em vários instantes: a imagem comparativa mostra um caso e não comprova melhoria global. Explicar no relatório que estruturas pouco densas, superfícies longas, oclusões e cantos parciais podem causar erros.
