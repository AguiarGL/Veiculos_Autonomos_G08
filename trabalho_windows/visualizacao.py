from pathlib import Path
from rosbags.highlevel import AnyReader
import numpy as np
import matplotlib.pyplot as plt

from referenciais import T, X_SENSOR, Y_SENSOR

# Localização da gravação
pasta_dados = (
    Path(__file__).resolve().parent
    / "lidar_esquerdo"
    / "data"
    / "lidar_esquerdo_20261130_142649"
)

# Leitura dos dados
with AnyReader([pasta_dados]) as reader:

    connections = [
        c for c in reader.connections
        if c.topic == "/left_laser/laserscan"
    ]

    for i, (connection, timestamp, rawdata) in enumerate(
        reader.messages(connections=connections), start=1
    ):
        if i < 41310:
            continue

        scan = reader.deserialize(
            rawdata, connection.msgtype
        )
        break

# Conversão de coordenadas polares para cartesianas
r = np.asarray(scan.ranges, dtype=float)

theta = (
    scan.angle_min
    + np.arange(len(r)) * scan.angle_increment
)

validos = (
    np.isfinite(r)
    & (r >= scan.range_min)
    & (r <= scan.range_max)
)

X = r[validos] * np.cos(theta[validos])
Y = r[validos] * np.sin(theta[validos])

# Transformação para o referencial do carro
P = np.vstack([
    X,
    Y,
    np.zeros(len(X)),
    np.ones(len(X))
])

P_carro = T @ P

# Visualização
plt.figure(figsize=(10, 8))

plt.scatter(
    P_carro[0], P_carro[1],
    s=5, c="blue", label="Pontos LiDAR"
)

plt.scatter(
    0, 0,
    c="red", label="Base link"
)

plt.scatter(
    X_SENSOR, Y_SENSOR,
    c="green", label="LiDAR direito"
)

plt.xlabel("X (m) - Frente do carro")
plt.ylabel("Y (m) - Esquerda do carro")
plt.title("LiDAR direito - Varrimento 41310")

plt.axis("equal")
plt.xlim(-20, 20)
plt.ylim(-20, 20)
plt.grid(True)
plt.legend()
plt.show()