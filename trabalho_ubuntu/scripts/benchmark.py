"""Compara a segmentação em scans reais e mede a capacidade do núcleo sem renderização."""
import argparse
import csv
import json
from pathlib import Path
import sys
import time

import numpy as np
from rosbags.highlevel import AnyReader

from processar_offline import CONFIG, configuracao, mensagens, stamp
from lidar_percecao.core import Percecao, pontos_polares


def segmentacao_original(x, y, r0, rd):
    """Referência adaptada de PythonRobotics/MIT para verificar a equivalência."""
    grupos = []
    for i in range(len(x)):
        r = r0 + rd * np.linalg.norm([x[i], y[i]])
        grupos.append({j for j in range(len(x)) if np.hypot(x[i]-x[j], y[i]-y[j]) <= r})
    i = 0
    while i < len(grupos):
        j = i + 1
        while j < len(grupos):
            if grupos[i] & grupos[j]:
                grupos[i] |= grupos.pop(j)
                j = i + 1
            else:
                j += 1
        i += 1
    return grupos


def ms(dados):
    return dict(media=float(np.mean(dados)), mediana=float(np.median(dados)),
                p95=float(np.percentile(dados, 95)), max=max(dados))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--config', type=Path, default=CONFIG)
    parser.add_argument('--n', type=int, default=100)
    args = parser.parse_args()
    if args.n < 2:
        parser.error('n deve ser pelo menos 2')
    p, geo, topico, _ = configuracao(args.config)
    motor = Percecao(p, geo)
    tempos = []
    antigo, atual = [], []
    with AnyReader([args.bag]) as reader:
        info = next(c for c in reader.connections if c.topic == topico)
        indices = set(np.linspace(1, info.msgcount, args.n, dtype=int))
        for i, (c, _, bruto) in enumerate(mensagens(reader, topico), 1):
            if i not in indices:
                continue
            scan = reader.deserialize(bruto, c.msgtype)
            r = motor.processar(scan, stamp(scan))
            tempos.append(r['processamento_ms'])
            if len(antigo) < 12:
                dist, theta, mascara = pontos_polares(scan, p)
                x, y = dist[mascara] * np.cos(theta[mascara]), dist[mascara] * np.sin(theta[mascara])
                t0 = time.perf_counter()
                a = segmentacao_original(x, y, p.segmento_r0, p.segmento_rd)
                antigo.append(1000*(time.perf_counter()-t0))
                t0 = time.perf_counter()
                b = motor.algoritmo._adoptive_range_segmentation(x, y)
                atual.append(1000*(time.perf_counter()-t0))
                assert a == b, f'Partições diferentes no scan {i}'
    print(json.dumps(dict(scans=len(tempos), processamento_ms=ms(tempos),
                          hz_nucleo=1000/float(np.mean(tempos)),
                          estimativa_completo_min=info.msgcount*float(np.mean(tempos))/60000,
                          segmentacao=dict(scans=len(antigo), particoes_identicas=True,
                                           anterior_ms=ms(antigo), atual_ms=ms(atual))), indent=2))


if __name__ == '__main__':
    main()
