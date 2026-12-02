"""Compara CSV por timestamp de gravação e o scan estático indexado a partir de 1."""
import argparse
import csv
import json
from pathlib import Path


def linhas(path):
    with path.open(newline='', encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def comparar(ubuntu, windows):
    resultado = {}
    classes = ('muros', 'edificios', 'carros', 'outros')
    for nome in ('video_1', 'video_2'):
        a = {r['bag_timestamp_ns']: r for r in linhas(ubuntu/nome/'deteccoes.csv')}
        b = {r['timestamp_ns']: r for r in linhas(windows/nome/'deteccoes.csv')}
        comuns = a.keys() & b.keys()
        resultado[nome] = dict(scans_ubuntu=len(a), scans_windows=len(b), scans_comuns=len(comuns),
                               mesmas_contagens=sum(all(a[t][k]==b[t][k] for k in classes) for t in comuns),
                               divergencias_por_classe={k: sum(a[t][k]!=b[t][k] for t in comuns) for k in classes})
    estatico = ubuntu / 'scan_41310'
    if not estatico.is_dir():
        estatico = ubuntu / 'validacao/scan_41310'
    with (estatico/'resultados.jsonl').open() as f:
        scan = json.loads(next(f))
    obtido = sorted([[round(tr[k], 2) for k in ('comprimento_m', 'largura_m', 'distancia_m')]
                     for tr in scan['tracks']], key=lambda t: -t[2])
    esperado = [[2.98, 1.49, 13.52], [4.96, .92, 8.04]]
    esperado_classes = {'muros': 1, 'edificios': 0, 'carros': 2, 'outros': 5}
    resultado['scan_41310'] = dict(indice_global=scan['varrimento_global'], header_ns=scan['timestamp_ns'],
                                   bag_ns=scan['bag_timestamp_ns'], contagens=scan['contagens'],
                                   carros_comprimento_largura_distancia_m=obtido, esperado_carros=esperado,
                                   esperado_contagens=esperado_classes,
                                   coincide=obtido == esperado and scan['contagens'] == esperado_classes)
    return resultado


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ubuntu', type=Path)
    parser.add_argument('windows', type=Path)
    args = parser.parse_args()
    print(json.dumps(comparar(args.ubuntu, args.windows), indent=2))
