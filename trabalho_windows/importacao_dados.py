from pathlib import Path
from rosbags.highlevel import AnyReader

# Localização da gravação original
pasta_projeto = Path(__file__).resolve().parent

pasta_dados = (
    pasta_projeto
    / "lidar_esquerdo"
    / "data"
    / "lidar_esquerdo_20261130_142649"
)

# Leitura dos dados MCAP
with AnyReader([pasta_dados]) as reader:

    print("Gravação importada com sucesso!")
    print("\nTópicos disponíveis:\n")

    for connection in reader.connections:
        print(
            connection.topic,
            connection.msgtype,
            connection.msgcount
        )