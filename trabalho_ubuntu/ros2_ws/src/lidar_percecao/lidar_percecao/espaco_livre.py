"""Grelha local instantânea: -1 desconhecido, 0 livre observado, 100 retorno."""
import numpy as np

from .core import pontos_polares


def grelha_observada(scan, motor, resolucao=.20, largura_m=44.):
    if not np.isfinite([resolucao, largura_m]).all() or not 0 < resolucao <= largura_m:
        raise ValueError('Resolução ou largura da grelha inválida')
    tamanho = int(np.ceil(largura_m / resolucao))
    origem = -tamanho * resolucao / 2
    grelha = np.full((tamanho, tamanho), -1, dtype=np.int8)
    r, theta, validos = pontos_polares(scan, motor.p)
    limites = r[validos, None]
    direcoes = np.column_stack((np.cos(theta[validos]), np.sin(theta[validos]))) @ motor.rotacao.T
    distancias = np.arange(motor.p.distancia_min_m, motor.p.distancia_max_m, resolucao / 2)
    raios, passos = np.where(distancias[None, :] < limites)
    livres = motor.sensor_xy + distancias[passos, None] * direcoes[raios]
    ocupados = motor.sensor_xy + limites * direcoes
    for pontos, valor in ((livres, 0), (ocupados, 100)):
        xy = np.floor((pontos - origem) / resolucao).astype(int)
        dentro = ((0 <= xy) & (xy < tamanho)).all(axis=1)
        x, y = xy[dentro].T
        grelha[y, x] = valor
    return origem, grelha
