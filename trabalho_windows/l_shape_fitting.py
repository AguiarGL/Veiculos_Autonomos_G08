from pathlib import Path
import sys
import numpy as np
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader

from referenciais import T, X_SENSOR, Y_SENSOR

# 1. Importar o algoritmo PythonRobotics

pasta_projeto = Path(__file__).resolve().parent

sys.path.insert(0, str(
    pasta_projeto
    / "algoritmos_externos"
    / "PythonRobotics-master"
))

from Mapping.rectangle_fitting.rectangle_fitting import LShapeFitting

# 2. Localização da gravação MCAP

pasta_dados = (
    pasta_projeto
    / "lidar_esquerdo"
    / "data"
    / "lidar_esquerdo_20261130_142649"
)

# 3. Selecionar um varrimento real

varrimento = 41310

with AnyReader([pasta_dados]) as reader:

    connections = [
        c for c in reader.connections
        if c.topic == "/left_laser/laserscan"
    ]

    for i, (connection, timestamp, rawdata) in enumerate(
        reader.messages(connections=connections), start=1
    ):
        if i == varrimento:
            scan = reader.deserialize(
                rawdata, connection.msgtype
            )
            break

# 4. Conversão dos pontos LiDAR

r = np.asarray(scan.ranges, dtype=float)

theta = (
    scan.angle_min
    + np.arange(len(r)) * scan.angle_increment
)

validos = (
    np.isfinite(r)
    & (r >= max(0.10, scan.range_min))
    & (r <= scan.range_max)
)

X = r[validos] * np.cos(theta[validos])
Y = r[validos] * np.sin(theta[validos])

# 5. Segmentação e L-Shape Fitting

algoritmo = LShapeFitting()

algoritmo.R0 = 0.15
algoritmo.Rd = 0.015

algoritmo.criteria = algoritmo.Criteria.CLOSENESS

retangulos, grupos = algoritmo.fitting(X, Y)

# 6. Transformação para o referencial do carro

def transformar(x, y):

    P = np.vstack([
        x,
        y,
        np.zeros(len(x)),
        np.ones(len(x))
    ])

    return T @ P

# 7. Visualização dos resultados

fig, ax = plt.subplots(figsize=(11, 9))

P = transformar(X, Y)

ax.scatter(
    P[0], P[1],
    s=5, c="lightgray"
)

total = 0

for i, (retangulo, grupo) in enumerate(
    zip(retangulos, grupos)
):

    if len(grupo) < 5:
        continue

    ids = list(grupo)

    pontos = transformar(X[ids], Y[ids])

    ax.scatter(
        pontos[0], pontos[1],
        s=10, color=plt.cm.tab20(i % 20)
    )

    retangulo.calc_rect_contour()

    contorno = transformar(
        retangulo.rect_c_x,
        retangulo.rect_c_y
    )

    ax.plot(
        contorno[0], contorno[1],
        color="red", linewidth=1.5
    )

    total += 1

ax.scatter(0, 0, c="red", label="Base link")
ax.scatter(X_SENSOR, Y_SENSOR, c="green", label="LiDAR")

ax.set_aspect("equal", adjustable="box")
ax.set_xlim(-20, 20)
ax.set_ylim(-20, 20)

ax.set_xlabel("X (m) - Frente do carro")
ax.set_ylabel("Y (m) - Esquerda do carro")

ax.set_title(
    f"L-Shape Fitting | Varrimento {varrimento}"
    f" | Grupos representados: {total}"
)

ax.grid(True)
ax.legend()

plt.show()