"""Processa o MCAP original diretamente e exporta resultados reproduzíveis."""
import argparse
import csv
from dataclasses import fields, replace
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time

import numpy as np
from rosbags.highlevel import AnyReader
import yaml

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / 'ros2_ws/src/lidar_percecao'))
from lidar_percecao.core import Parametros, Percecao
from lidar_percecao.geometria import Geometria

INTERVALOS = {'video_1': '2026-11-30T14:39:44.710Z', 'video_2': '2026-11-30T14:45:42.363Z'}
CONFIG = RAIZ / 'ros2_ws/src/lidar_percecao/config/percecao.yaml'
BAG = Path.home() / 'veiculos_autonomos/lidar_esquerdo/data/lidar_esquerdo_20261130_142649'
BASE = ['timestamp_ns', 'bag_timestamp_ns', 'tempo_s', 'varrimento', 'varrimento_global']
DET = BASE + ['pontos_antes', 'pontos_depois', 'muros', 'edificios', 'carros', 'outros',
              'pontos_sem_classe', 'processamento_ms']
TRACK = BASE + ['id', 'x_m', 'y_m', 'comprimento_m', 'largura_m', 'orientacao_rad', 'distancia_m',
                'velocidade_relativa_m_s', 'estado']


def timestamp_ns(texto):
    dt = datetime.fromisoformat(texto)
    if dt.tzinfo is None:
        raise ValueError('Indica o fuso horário do instante, por exemplo 2026-11-30T14:39:44.710Z')
    dt = dt.astimezone(timezone.utc)
    return int(dt.replace(microsecond=0).timestamp()) * 10**9 + dt.microsecond * 1000


def escrever_json(caminho, dados):
    caminho.write_text(json.dumps(dados, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def configuracao(caminho):
    valores = yaml.safe_load(caminho.read_text())['lidar_percecao']['ros__parameters']
    parametros = Parametros(**{f.name: valores[f.name] for f in fields(Parametros) if f.name in valores})
    geometria = Geometria(**{f.name: valores[f.name] for f in fields(Geometria) if f.name in valores})
    return parametros, geometria, valores['scan_topic'], valores.get('passo', 1)


def mensagens(reader, topico):
    conexoes = [c for c in reader.connections if c.topic == topico and c.msgtype == 'sensor_msgs/msg/LaserScan']
    if not conexoes:
        raise ValueError(f'Tópico LaserScan ausente: {topico}')
    return reader.messages(connections=conexoes)


def stamp(scan):
    return scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec


def exportar(args, nome, inicio, parametros, geometria, topico, passo):
    destino = args.saida / nome
    if destino.exists():
        raise FileExistsError(f'Pasta já existe: {destino}')
    destino.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=f'.{nome}.', dir=destino.parent) as temporaria:
        parcial = Path(temporaria) / nome
        parcial.mkdir()
        metadados = processar_intervalo(args, nome, inicio, parametros, geometria, topico, passo, parcial)
        parcial.rename(destino)
    print(f'{destino}: {metadados["varrimentos_processados"]}/{metadados["scans_disponiveis"]} varrimentos, '
          f'p95 {metadados["processamento_ms"]["p95"]:.2f} ms', flush=True)


def processar_intervalo(args, nome, inicio, parametros, geometria, topico, passo, parcial):
    motor = Percecao(parametros, geometria)
    digest = sha256()
    medidas = []
    recebidos = 0
    inicio_cpu = time.perf_counter()
    primeiro_stamp = ultimo_stamp = None
    with AnyReader([args.bag]) as reader:
        origem = reader.start_time if inicio is None else timestamp_ns(inicio)
        fim = reader.end_time if args.completo else origem + round(args.duracao * 1e9)
        if args.scan is None and (reader.start_time > origem or reader.end_time < fim):
            raise ValueError('O MCAP não cobre o intervalo pedido')
        with ((parcial / 'resultados.jsonl').open('w', encoding='utf-8') as fj,
              (parcial / 'deteccoes.csv').open('w', encoding='utf-8', newline='') as fd,
              (parcial / 'tracking.csv').open('w', encoding='utf-8', newline='') as ft):
            wd = csv.DictWriter(fd, fieldnames=DET)
            wt = csv.DictWriter(ft, fieldnames=TRACK)
            wd.writeheader()
            wt.writeheader()
            for global_, (c, t, bruto) in enumerate(mensagens(reader, topico), 1):
                if args.scan is not None:
                    if global_ != args.scan:
                        continue
                    origem = t
                    fim = t + 1
                elif t < origem:
                    continue
                elif t >= fim:
                    break
                recebidos += 1
                digest.update(bruto)
                if (recebidos - 1) % passo:
                    continue
                scan = reader.deserialize(bruto, c.msgtype)
                original = stamp(scan)
                if primeiro_stamp is None:
                    primeiro_stamp = original
                ultimo_stamp = original
                result = motor.processar(scan, original, (t - origem) / 1e9)
                result.update(varrimento=recebidos, varrimento_global=global_, bag_timestamp_ns=t)
                fj.write(json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(',', ':')) + '\n')
                deteccao = {**result, **result['contagens']}
                wd.writerow({k: deteccao[k] for k in DET})
                for tr in result['tracks']:
                    wt.writerow({k: (tr if k in tr else result)[k] for k in TRACK})
                medidas.append(result['processamento_ms'])
                if len(medidas) % 500 == 0:
                    print(f'{nome}: {len(medidas)} scans processados', flush=True)
                if args.scan is not None:
                    break
    if not medidas:
        raise ValueError(f'Nenhum LaserScan encontrado em {nome}')
    decorrido = time.perf_counter() - inicio_cpu
    duracao = (fim - origem) / 1e9
    span = (ultimo_stamp - primeiro_stamp) / 1e9
    metadados = {
        'bag': str(args.bag), 'topico': topico, 'inicio_ns': origem, 'fim_exclusivo_ns': fim,
        'inicio_utc': datetime.fromtimestamp(origem/1e9, timezone.utc).isoformat(),
        'duracao_dados_s': duracao, 'passo': passo, 'scans_disponiveis': recebidos,
        'varrimentos_processados': len(medidas), 'ignorados_intencionalmente': recebidos - len(medidas),
        'perdidos_no_exportador': 0, 'sha256_payloads_laserscan': digest.hexdigest(),
        'hz_no_tempo_dos_dados': (len(medidas) - 1) / span if span > 0 else None,
        'tempo_execucao_s': decorrido, 'hz_execucao_com_leitura_e_escrita': len(medidas) / decorrido,
        'processamento_ms': dict(media=float(np.mean(medidas)), mediana=float(np.median(medidas)),
                                 p95=float(np.percentile(medidas, 95)), max=max(medidas),
                                 min=min(medidas), desvio_padrao=float(np.std(medidas))),
        'parametros': vars(parametros), 'geometria': vars(geometria),
    }
    escrever_json(parcial / 'metadados.json', metadados)
    return metadados


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, default=BAG)
    parser.add_argument('--config', type=Path, default=CONFIG)
    parser.add_argument('--saida', type=Path, required=True)
    escolha = parser.add_mutually_exclusive_group()
    escolha.add_argument('--intervalo', choices=['todos', *INTERVALOS])
    escolha.add_argument('--inicio', help='ISO 8601 com fuso horário')
    escolha.add_argument('--scan', type=int, help='Índice global do LaserScan, a partir de 1')
    escolha.add_argument('--completo', action='store_true')
    parser.add_argument('--duracao', type=float, default=20.)
    parser.add_argument('--nome')
    parser.add_argument('--passo', type=int)
    parser.add_argument('--limiar', type=float)
    parser.add_argument('--tracking', choices=['guloso', 'hungaro'])
    args = parser.parse_args()
    p, geo, topico, passo_config = configuracao(args.config)
    passo = args.passo if args.passo is not None else passo_config
    if args.limiar is not None:
        p = replace(p, limiar_m=args.limiar)
    if args.tracking:
        p = replace(p, tracking_metodo=args.tracking)
    if passo < 1 or not np.isfinite(args.duracao) or args.duracao <= 0 or (args.scan is not None and args.scan < 1):
        parser.error('passo, duração e índice têm de ser positivos')
    if args.nome and (Path(args.nome).name != args.nome or args.nome in ('.', '..')):
        parser.error('nome tem de identificar uma única pasta')
    if args.inicio or args.scan or args.completo:
        nome = args.nome or (f'scan_{args.scan}' if args.scan else 'completo' if args.completo else 'intervalo')
        exportar(args, nome, args.inicio, p, geo, topico, passo)
    else:
        if args.nome and args.intervalo in (None, 'todos'):
            parser.error('--nome requer um intervalo individual')
        for nome, inicio in INTERVALOS.items():
            if args.intervalo in (None, 'todos', nome):
                exportar(args, args.nome or nome, inicio, p, geo, topico, passo)


if __name__ == '__main__':
    main()
