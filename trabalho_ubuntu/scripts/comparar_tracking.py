"""Compara associações no mesmo conjunto de deteções, sem anotações físicas."""
import argparse
from collections import defaultdict
from copy import deepcopy
import json
from pathlib import Path
import sys
import time

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / 'ros2_ws/src/lidar_percecao'))
from lidar_percecao.tracking import Tracker


def comparar(pasta):
    linhas = [json.loads(linha) for linha in (pasta / 'resultados.jsonl').open()]
    p = json.loads((pasta / 'metadados.json').read_text())['parametros']
    metricas = {}
    for metodo in ('guloso', 'hungaro'):
        tracker = Tracker(p['tracking_distancia_m'], p['tracking_perdidos'], p['tracking_historico'],
                          p['tracking_intervalo_s'], metodo)
        historias = defaultdict(list)
        saltos = []
        tempos = []
        for i, linha in enumerate(linhas):
            carros = deepcopy([o for o in linha['objetos'] if o['classe'] == 'carro'])
            tic = time.perf_counter_ns()
            observacoes = tracker.atualizar(carros, linha['timestamp_ns'])
            tempos.append((time.perf_counter_ns()-tic)/1e6)
            for obs in observacoes:
                historias[obs['id']].append((i, linha['tempo_s']))
                if len(obs['trajetoria']) > 1:
                    a, b = np.array(obs['trajetoria'][-2:])
                    saltos.append(np.linalg.norm(b-a))
        metricas[metodo] = dict(
            ids=len(historias), ids_com_uma_observacao=sum(len(h) == 1 for h in historias.values()),
            observacoes=sum(map(len, historias.values())),
            lacunas=sum(b[0]-a[0]>1 for h in historias.values() for a,b in zip(h,h[1:])),
            duracao_media_id_s=float(np.mean([h[-1][1]-h[0][1] for h in historias.values()])) if historias else None,
            p95_passo_associado_m=float(np.percentile(saltos, 95)) if saltos else None,
            mediana_ms=float(np.median(tempos)),
        )
    return metricas


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pastas', type=Path, nargs='+')
    args = parser.parse_args()
    print(json.dumps({pasta.name: comparar(pasta) for pasta in args.pastas}, indent=2, allow_nan=False))
