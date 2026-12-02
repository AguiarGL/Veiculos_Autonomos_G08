import numpy as np

# Posição do LiDAR direito relativamente ao base_link
# Valores provisórios - instalação simétrica

X_SENSOR = 1.8575
Y_SENSOR = -0.76
Z_SENSOR = 0.37

# Orientação do sensor
YAW = np.deg2rad(-45)

# Matriz de transformação homogénea
T = np.array([
    [np.cos(YAW), -np.sin(YAW), 0, X_SENSOR],
    [np.sin(YAW),  np.cos(YAW), 0, Y_SENSOR],
    [0,           0,           1, Z_SENSOR],
    [0,           0,           0, 1]
])

if __name__ == "__main__":
    print("Transformação do LiDAR direito:")
    print(T)