"""Gera gráficos e estatísticas a partir dos CSV, sem novo processamento LiDAR."""
import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

CLASSES = {'muros': ('Muros', '#208348'), 'edificios': ('Edifícios', '#2a61c8'),
           'carros': ('Carros', '#bc2138'), 'outros': ('Outros', '#c26a15')}
CAMPOS = {'distancia_m': 'Distância ao base_link (m)', 'x_m': 'X (m)', 'y_m': 'Y (m)',
          'comprimento_m': 'Comprimento aparente (m)', 'largura_m': 'Largura aparente (m)',
          'velocidade_relativa_m_s': 'Velocidade relativa aparente (m/s)'}


def ler(caminho, campos):
    with caminho.open(encoding='utf-8-sig', newline='') as ficheiro:
        leitor = csv.DictReader(ficheiro)
        faltam = set(campos) - set(leitor.fieldnames or [])
        if faltam:
            raise ValueError(f'{caminho}: faltam colunas {sorted(faltam)}')
        return [{k: float(row[k]) if row[k] else np.nan for k in campos} for row in leitor]


def guardar(fig, pasta, nome):
    fig.tight_layout()
    for extensao in ('png', 'svg'):
        fig.savefig(pasta / f'{nome}.{extensao}', dpi=220)
    plt.close(fig)


def eixos(n=1):
    return plt.subplots(n, 1, figsize=(10, 4 if n == 1 else 2.8*n), sharex=n > 1, squeeze=False)


def estatistica(valores):
    v = np.asarray(list(valores))
    v = v[np.isfinite(v)]
    if not len(v):
        return dict(n=0, media=None, mediana=None, min=None, max=None, desvio_padrao=None)
    return dict(n=len(v), media=float(np.mean(v)), mediana=float(np.median(v)),
                min=float(np.min(v)), max=float(np.max(v)), desvio_padrao=float(np.std(v)))


def analisar(pasta):
    det = ler(pasta / 'deteccoes.csv', ['tempo_s', 'varrimento', 'processamento_ms', *CLASSES])
    tracks = ler(pasta / 'tracking.csv', ['tempo_s', 'varrimento', 'id', *CAMPOS])
    if not det:
        raise ValueError(f'{pasta}: deteccoes.csv está vazio')
    saida = pasta / 'graficos'
    saida.mkdir(exist_ok=True)
    grupos = defaultdict(list)
    for tr in tracks:
        grupos[int(tr['id'])].append(tr)
    cores = plt.get_cmap('tab20')
    tempo = np.array([r['tempo_s'] for r in det])

    fig, [[ax]] = eixos()
    for campo, (rotulo, cor) in CLASSES.items():
        ax.plot(tempo, [r[campo] for r in det], color=cor, label=rotulo)
    ax.set(title=f'{pasta.name} · Deteções por varrimento', xlabel='Tempo no intervalo (s)', ylabel='Deteções')
    ax.legend(ncols=4)
    ax.grid(alpha=.22)
    guardar(fig, saida, 'obstaculos')

    for nome, campos in [('distancias', ['distancia_m']), ('coordenadas', ['x_m', 'y_m']),
                         ('dimensoes', ['comprimento_m', 'largura_m']),
                         ('velocidades', ['velocidade_relativa_m_s'])]:
        fig, axs = eixos(len(campos))
        for (ax,), campo in zip(axs, campos):
            for i, (tid, obs) in enumerate(grupos.items()):
                ax.plot([r['tempo_s'] for r in obs], [r[campo] for r in obs], '.',
                        color=cores(i % 20), markersize=2.8, label=f'ID {tid}')
            ax.set(ylabel=CAMPOS[campo])
            ax.grid(alpha=.22)
            if not grupos:
                ax.text(.5, .5, 'Sem observações de possíveis carros', transform=ax.transAxes, ha='center')
        axs[-1, 0].set(xlabel='Tempo no intervalo (s)')
        axs[0, 0].set_title(f'{pasta.name} · {nome.capitalize()}')
        if 0 < len(grupos) <= 16:
            axs[0, 0].legend(fontsize=7, ncols=4)
        guardar(fig, saida, nome)

    fig, [[ax]] = eixos()
    for i, (tid, obs) in enumerate(grupos.items()):
        ax.plot([r['x_m'] for r in obs], [r['y_m'] for r in obs], '.',
                color=cores(i % 20), markersize=3, label=f'ID {tid}')
    if 0 < len(grupos) <= 16:
        ax.legend(fontsize=7, ncols=3)
    ax.set(title=f'{pasta.name} · Trajetórias relativas observadas', xlabel='X (m)', ylabel='Y (m)', aspect='equal')
    ax.grid(alpha=.22)
    guardar(fig, saida, 'trajetorias')

    fig, [[ax]] = eixos()
    pos = {int(det_i['varrimento']): i for i, det_i in enumerate(det)}
    por_id = []
    for i, (tid, obs) in enumerate(sorted(grupos.items())):
        ax.plot([r['tempo_s'] for r in obs], [tid] * len(obs), '.',
                color=cores(i % 20), markersize=3)
        idx = [pos[int(r['varrimento'])] for r in obs]
        por_id.append(dict(id=tid, observacoes=len(obs), primeiro_s=obs[0]['tempo_s'],
                           ultimo_s=obs[-1]['tempo_s'], duracao_s=obs[-1]['tempo_s'] - obs[0]['tempo_s'],
                           lacunas=sum(b-a > 1 for a, b in zip(idx, idx[1:])),
                           varrimentos_ausentes=idx[-1]-idx[0]+1-len(idx)))
    ax.set(title=f'{pasta.name} · Continuidade dos IDs', xlabel='Tempo no intervalo (s)', ylabel='ID')
    ax.grid(alpha=.22)
    guardar(fig, saida, 'continuidade_ids')
    with (saida / 'estatisticas_ids.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['id', 'observacoes', 'primeiro_s', 'ultimo_s',
                                               'duracao_s', 'lacunas', 'varrimentos_ausentes'])
        writer.writeheader()
        writer.writerows(por_id)

    ms = np.array([r['processamento_ms'] for r in det])
    fig, [[ax]] = eixos()
    ax.plot(tempo, ms, linewidth=.85, color='#226083')
    ax.set(title=f'{pasta.name} · Tempo de processamento', xlabel='Tempo no intervalo (s)', ylabel='Latência (ms)')
    ax.grid(alpha=.22)
    guardar(fig, saida, 'tempo_processamento')
    fig, [[ax]] = eixos()
    ax.hist(ms, bins='auto', color='#226083')
    ax.axvline(np.percentile(ms, 95), c='#ae4729', linestyle='--', label='P95')
    ax.set(title=f'{pasta.name} · Distribuição da latência', xlabel='Latência (ms)', ylabel='Varrimentos')
    ax.legend()
    guardar(fig, saida, 'distribuicao_processamento')

    meta = pasta / 'metadados.json'
    span = tempo[-1]-tempo[0]
    resumo = dict(varrimentos=len(det), observacoes_carros=len(tracks), ids_distintos=len(grupos),
                  percentagem_com_carros=100*sum(r['carros'] > 0 for r in det)/len(det),
                  hz_efetiva=(json.loads(meta.read_text())['hz_no_tempo_dos_dados'] if meta.exists()
                               else (len(det)-1)/span if span > 0 else None),
                  processamento_ms={**estatistica(ms), 'p95': float(np.percentile(ms, 95))},
                  contagens={k: estatistica(r[k] for r in det) for k in CLASSES},
                  observacoes={k: estatistica(r[k] for r in tracks) for k in CAMPOS})
    (saida / 'resumo.json').write_text(json.dumps(resumo, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    print(f'Gráficos: {saida}', flush=True)
    return resumo


def comparar(pasta, resumos):
    saida = pasta / 'graficos'
    saida.mkdir(exist_ok=True)
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.9))
    for ax, rotulo, valores in zip(axs, ('Carros por scan (média)', 'Scans com carros (%)', 'Latência P95 (ms)'),
                                  ([r['contagens']['carros']['media'] for r in resumos.values()],
                                   [r['percentagem_com_carros'] for r in resumos.values()],
                                   [r['processamento_ms']['p95'] for r in resumos.values()])):
        ax.bar([n.replace('_', ' ') for n in resumos], valores, color='#226083')
        ax.set_title(rotulo, fontsize=11)
        ax.tick_params(axis='x', labelsize=8)
        ax.grid(axis='y', alpha=.22)
    guardar(fig, saida, 'comparacao_intervalos')
    (saida / 'comparacao_intervalos.json').write_text(json.dumps(resumos, indent=2, ensure_ascii=False) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pasta', type=Path)
    args = parser.parse_args()
    pastas = [args.pasta] if (args.pasta / 'deteccoes.csv').exists() else sorted(
        p.parent for p in args.pasta.glob('*/deteccoes.csv'))
    if not pastas:
        parser.error('Não foram encontrados CSV de deteções')
    resumos = {pasta.name: analisar(pasta) for pasta in pastas}
    if len(resumos) > 1:
        comparar(args.pasta, resumos)


if __name__ == '__main__':
    main()
