"""Comparar o filtro de vizinhança de filtragem.m no mesmo scan real."""
from pathlib import Path
from datetime import datetime, timezone
import csv
import copy
import json
import runpy
import sys
import warnings
import argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--limiar', type=float, default=.18, help='Distância máxima ao vizinho consecutivo, em metros (antes: 0.20)')
    parser.add_argument('--timestamp-ns', type=int, default=1796049956620463982, help='Mesmo varrimento da comparação anterior')
    args = parser.parse_args()
    if not 0 < args.limiar <= 1:
        parser.error('O limiar deve estar entre 0 e 1 metro.')
    projeto = Path(__file__).resolve().parent
    sys.path.insert(0, str(projeto))
    modulo = runpy.run_path(str(projeto / 'deteccao_dinamica_tracking.py'))
    processar = modulo['processar_varrimento']
    globais = processar.__globals__
    exportacao = projeto / 'resultados' / 'exportacao_20261201_023710_882377'
    rows = []
    for intervalo in ['video_2', 'video_1']:
        with (exportacao / intervalo / 'deteccoes.csv').open() as f:
            rows.extend(dict(r, intervalo=intervalo) for r in csv.DictReader(f))
    # Preferir o centro do intervalo, com pelo menos um carro e um muro.
    elegiveis = [r for r in rows if int(r['carros']) >= 1 and int(r['muros']) >= 1]
    candidatos = sorted(elegiveis, key=lambda r: (-int(r['muros']), -int(r['carros'])))
    candidatos = candidatos[::max(1, len(candidatos)//100)]
    candidatos = [r for r in elegiveis if int(r['timestamp_ns']) == args.timestamp_ns]
    pasta = projeto / 'resultados' / datetime.now().strftime('comparacao_filtro_%Y%m%d_%H%M%S_%f')
    pasta.mkdir()
    with AnyReader([modulo['pasta_dados']]) as reader:
        conexoes = [c for c in reader.connections if c.topic == '/left_laser/laserscan']
        for row in candidatos:
            timestamp = int(row['timestamp_ns'])
            c, ts, raw = next(reader.messages(connections=conexoes, start=timestamp, stop=timestamp+1))
            scan = reader.deserialize(raw, c.msgtype)
            r = np.asarray(scan.ranges, dtype=float)
            theta = scan.angle_min + np.arange(len(r))*scan.angle_increment
            validos = np.isfinite(r) & (r >= max(.1, scan.range_min)) & (r <= min(20., scan.range_max))
            with np.errstate(invalid='ignore'):
                x, y = r*np.cos(theta), r*np.sin(theta)
                d = np.hypot(np.diff(x), np.diff(y))
            pares = validos[:-1] & validos[1:] & (d <= args.limiar)
            manter = validos & (np.r_[False, pares] | np.r_[pares, False])
            filtrado = copy.copy(scan)
            filtrado.ranges = np.asarray(scan.ranges, dtype=float).copy()
            filtrado.ranges[~manter] = np.nan
            fig, axes = plt.subplots(1, 2, figsize=(18, 9.5))
            contagens = []
            for ax, dados, titulo in zip(axes, [scan, filtrado], ['Sem filtro de ruído', f'Com filtro de ruído — vizinhança ≤ {args.limiar:.2f} m'.replace('.', ',')]):
                globais['ax'] = ax
                globais['tracks'].clear()
                globais['proximo_id'] = 1
                with warnings.catch_warnings():
                    warnings.simplefilter('ignore', FutureWarning)
                    contagem, _ = processar(dados, int(row['varrimento']), float(row['tempo_s']))
                contagens.append(contagem)
                # Não apresentar uma velocidade sem duas observações.
                for texto in ax.texts:
                    if texto.get_text().startswith('Carro ID'):
                        texto.set_text(texto.get_text().split('\nv rel.')[0])
                ax.set_title(f"{titulo}\nMuros: {contagem['muros']} | Carros: {contagem['carros']} | Edifícios: {contagem['edificios']} | Outros: {contagem['outros']}", fontsize=11)
                ax.legend(fontsize=8, loc='upper left')
                for texto in ax.get_legend().get_texts():
                    if texto.get_text() == 'LiDAR direito':
                        texto.set_text('LiDAR (transformação existente)')
            if not all(c['carros'] >= 1 and c['muros'] >= 1 for c in contagens):
                plt.close(fig)
                continue
            utc = datetime.fromtimestamp(ts/1e9, tz=timezone.utc).isoformat(timespec='milliseconds')
            fig.suptitle(f'Comparação da filtragem de ruído — mesmo varrimento\n{utc} | varrimento {row["varrimento"]} de {row["intervalo"]}', fontsize=15)
            fig.text(.5, .025, f'Em ambos: medições válidas entre 0,10 e 20 m; mesma escala e algoritmos de deteção.\nPontos antes: {validos.sum()} | depois: {manter.sum()} | removidos pelo filtro de vizinhança: {(validos & ~manter).sum()}', ha='center', fontsize=11)
            fig.tight_layout(rect=(0, .15, 1, .92))
            fig.savefig(pasta / 'comparacao_com_sem_filtro.png', dpi=200)
            fig.savefig(pasta / 'comparacao_com_sem_filtro.svg')
            plt.close(fig)
            (pasta / 'metadados.json').write_text(json.dumps({
                'timestamp_ns': ts, 'utc': utc, 'intervalo': row['intervalo'], 'varrimento_no_intervalo': int(row['varrimento']),
                'pontos_antes': int(validos.sum()), 'pontos_depois': int(manter.sum()),
                'pontos_removidos': int((validos & ~manter).sum()), 'limiar_vizinhanca_m': args.limiar,
                'sem_filtro': contagens[0], 'com_filtro': contagens[1],
                'metodo': f'Filtro de filtragem.m; conserva pontos com pelo menos um vizinho angular consecutivo a até {args.limiar:.2f} m. Limites de distância iguais em ambos os painéis.',
                'nota': 'Classificações geométricas de possíveis objetos, sem validação manual. Transformação de referenciais.py preservada. O filtro não foi aplicado aos vídeos anteriores.',
            }, ensure_ascii=False, indent=2), encoding='utf-8')
            print(pasta, flush=True)
            break
        else:
            raise RuntimeError('Não encontrado um scan com carros e muros nas duas condições entre os candidatos avaliados.')
    plt.close('all')


if __name__ == '__main__':
    main()
