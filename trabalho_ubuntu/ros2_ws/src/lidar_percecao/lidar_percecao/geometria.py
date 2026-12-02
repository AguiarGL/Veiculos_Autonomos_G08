"""Extrínseca provisória usada no processamento e no TF do projeto."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Geometria:
    frame_base: str = 'base_link'
    frame_sensor: str = 'right_laser'
    frame_origem: str = 'left_laser'
    x: float = 1.8575
    y: float = -0.76
    z: float = 0.37
    roll: float = 0.
    pitch: float = 0.
    yaw: float = -np.pi / 4

    def __post_init__(self):
        if (not self.frame_base or not self.frame_sensor or not self.frame_origem
                or self.frame_base in (self.frame_sensor, self.frame_origem)
                or not np.isfinite([self.x, self.y, self.z, self.roll, self.pitch, self.yaw]).all()):
            raise ValueError('Extrínseca inválida')

    def rotacao(self):
        return Rotation.from_euler('xyz', [self.roll, self.pitch, self.yaw])

    def matriz_homogenea(self):
        if self.roll == 0. and self.pitch == 0.:
            c, s = np.cos(self.yaw), np.sin(self.yaw)
            rot = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
        else:
            rot = self.rotacao().as_matrix()
        matriz = np.eye(4)
        matriz[:3, :3] = rot
        matriz[:3, 3] = (self.x, self.y, self.z)
        return matriz
