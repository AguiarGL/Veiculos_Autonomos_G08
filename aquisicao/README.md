# Aquisição

Esta é a configuração usada para receber dados do LiDAR e os guardar num rosbag MCAP.

- [`config/lidar.yaml`](config/lidar.yaml) define a ligação ao sensor.
- [`urdf/`](urdf/) define a posição do sensor no modelo do veículo.
- [`caracterizacao/`](caracterizacao/) guarda exemplos do varrimento e dos parâmetros lidos.
- [`metadados/`](metadados/) contém a duração, os tópicos e as contagens das gravações.

Para uma nova recolha, com o computador ligado à rede do ATLASCAR2 e Docker disponível, corre estes comandos nesta pasta:

```bash
docker compose build driver
./iniciar_aquisicao.sh
./gravar_dados.sh
```

O último comando pede o caminho de montagem do disco externo. Termina a gravação com `Ctrl+C` e para os serviços com `./terminar_aquisicao.sh`. Para analisar uma gravação já feita, segue o [guia de Ubuntu](../trabalho_ubuntu/README.md).
