"""Recortar apenas os dois intervalos e preservar /tf_static, sem alterar a fonte."""
from pathlib import Path
import argparse
import hashlib
import json
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer, StoragePlugin

INTERVALOS = {'video_1': 1796049584710000000, 'video_2': 1796049942363000000}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('origem', type=Path)
    parser.add_argument('--saida', type=Path, default=Path(__file__).resolve().parents[1]/'dados')
    args = parser.parse_args()
    args.saida.mkdir(parents=True, exist_ok=True)
    with AnyReader([args.origem]) as reader:
        scans = [c for c in reader.connections if c.topic == '/left_laser/laserscan']
        tfcs = [c for c in reader.connections if c.topic == '/tf_static']
        if not scans or not tfcs:
            raise RuntimeError('Faltam LaserScan ou /tf_static na gravação.')
        for nome, inicio in INTERVALOS.items():
            fim = inicio + 20*10**9
            estaticas = list(reader.messages(connections=tfcs, stop=inicio+1))
            # /tf_static pode ter múltiplas ligações: preservar todas as mensagens conhecidas.
            if not estaticas:
                raise RuntimeError('Não existe transformação estática anterior ao intervalo.')
            destino = args.saida/nome
            total = 0
            primeiro = ultimo = None
            digest = hashlib.sha256()
            with Writer(destino, version=9, storage_plugin=StoragePlugin.MCAP) as writer:
                mapa = {}
                for c in scans+tfcs:
                    mapa[c.id] = writer.add_connection(c.topic, c.msgtype, msgdef=c.msgdef.data, rihs01=c.digest, offered_qos_profiles=c.ext.offered_qos_profiles)
                for c, _, raw in estaticas:
                    writer.write(mapa[c.id], inicio, raw)
                for c, t, raw in reader.messages(connections=scans, start=inicio, stop=fim):
                    writer.write(mapa[c.id], t, raw)
                    digest.update(raw)
                    primeiro = t if primeiro is None else primeiro
                    ultimo = t
                    total += 1
            if total == 0:
                raise RuntimeError(f'Intervalo vazio: {nome}')
            (args.saida/f'{nome}_proveniencia.json').write_text(json.dumps(dict(origem=str(args.origem), inicio_ns=inicio, fim_exclusivo_ns=fim, scans=total, primeiro_scan_ns=primeiro, ultimo_scan_ns=ultimo, sha256_payloads_laserscan=digest.hexdigest(), tf_static_mensagens=len(estaticas)), indent=2), encoding='utf-8')
            print(f'{nome}: {total} scans, dados originais preservados', flush=True)


if __name__ == '__main__':
    main()
