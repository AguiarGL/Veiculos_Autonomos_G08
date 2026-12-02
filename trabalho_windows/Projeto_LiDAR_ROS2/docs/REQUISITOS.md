# Correspondência com o excerto e os guiões

## Sistema de Perceção (objetivo desta pasta)

| Pedido | Implementação | Verificação |
|---|---|---|
| Aplicação recebe dados sensoriais | node_percecao subscreve LaserScan | Teste ROS preparado; exige Ubuntu/Docker |
| Publicar informação processada | Resultado.msg, Objeto.msg e Track.msg | Contrato explícito; teste ROS inclui ida/volta |
| Coordenadas/localização e classe | Geometria em base_link e classificação heurística | Testável nos resultados offline; qualidade precisa de anotação manual |
| Outra aplicação subscreve resultados | node_visualizacao subscreve Resultado | Não importa o motor de deteção |
| Mapa local 2D | MarkerArray para RViz, mais renderer offline | Imagens/MP4 offline e teste de mensagens visualizadas |
| Reutilização por outros grupos | Pacote lidar_interfaces independente | Confirmar convenções do repositório comum |
| Dados recolhidos pelo grupo | Dois recortes do MCAP original, headers e payloads preservados | SHA-256 e contagens de 997 scans por intervalo |

## Enunciado geral — integração e aquisição

- ROS 2 Jazzy e Fast DDS configurados no Docker. `BASE_IMAGE` é configurável: substituir pela imagem oficial dos docentes quando o identificador for conhecido. A predefinição ros:jazzy-ros-base é de desenvolvimento, não prova conformidade com a imagem base comum.
- Driver, perceção, visualização e geometria têm serviços separados. Compilação e hardware ainda precisam de execução no ambiente de entrega.
- IP/porta foram copiados da caracterização disponível; confirmar na rede real. `ROS_DOMAIN_ID=42` é um valor de exemplo herdado, não um domínio oficial confirmado.
- A gravação contém `/tf_static`. `/tf` tem zero mensagens na origem; para um sensor fixo isso não invalida a transformação estática, mas deve ser explicado no relatório, sem inventar movimentos do veículo.
- Os nomes próprios desta aplicação e as mensagens devem ser harmonizados com as convenções do repositório comum.

## Elementos que software e imagens não comprovam

1. Identificação do grupo e autoria final; substituir o contacto placeholder do package.xml/setup.py antes da entrega.
2. Especificações físicas, alimentação, rede e fixação do sensor efetivamente usado; confirmar com o equipamento/documentação.
3. Datas e trajeto real com mapa e imagens do local; não inferir a rota a partir do LiDAR 2D sem georreferenciação.
4. Relatório PDF, apresentação de até 15 minutos e repositório GitHub acessível aos docentes, com os respetivos links.
5. Validação manual de falsos positivos/falhas e estabilidade dos IDs. Os tempos de processamento medidos são métricas de custo, não métricas de precisão.
6. Execução real de `scripts/testar_ros.sh` e teste da imagem base, tópicos, rede e driver no ambiente Ubuntu escolhido.

## Fontes dos critérios

- «Veículos Autónomos - Avaliação do Projeto Prático - Parte 1.pdf»: Sistema de Perceção, Resultados, Relatório, Apresentação e Repositório GitHub.
- «Veículos Autónomos - Projeto Prático_v1.pdf»: parte 1, ROS 2 Jazzy, contentores, aquisição e interface reutilizável de processamento.

Esta lista não declara aprovação de itens que dependem do professor, hardware ou informação do grupo. Os relatórios JSON gerados identificam separadamente o estado offline e o estado ROS.
