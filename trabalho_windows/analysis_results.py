"""Gerar gráficos a partir dos CSV, sem voltar a processar o rosbag."""
from pathlib import Path
import argparse
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def ler(caminho, campos):
    with caminho.open(encoding='utf-8-sig', newline='') as ficheiro:
        leitor = csv.DictReader(ficheiro)
        faltam = set(campos) - set(leitor.fieldnames or [])
        if faltam:
            raise ValueError(f'{caminho}: faltam colunas {sorted(faltam)}')
        return [{k: float(row[k]) if row[k] else np.nan for k in campos} for row in leitor]


def guardar(fig, pasta, nome):
    fig.tight_layout()
    fig.savefig(pasta / nome, dpi=180)
    plt.close(fig)


def analisar(pasta):
    det = ler(pasta / 'deteccoes.csv', ['tempo_s', 'muros', 'edificios', 'carros', 'outros', 'processamento_ms'])
    tr = ler(pasta / 'tracking.csv', ['tempo_s', 'id', 'x_m', 'y_m', 'comprimento_m', 'largura_m', 'distancia_m', 'velocidade_relativa_m_s'])
    if not det:
        raise ValueError(f'{pasta}: deteccoes.csv está vazio')
    saida = pasta / 'graficos'
    saida.mkdir(exist_ok=True)
    ids = sorted({int(row['id']) for row in tr})
    grupos = {i: [row for row in tr if int(row['id']) == i] for i in ids}
    tempo = [r['tempo_s'] for r in det]
    fig, ax = plt.subplots(figsize=(11, 5))
    for campo, label in [('muros', 'Muros'), ('edificios', 'Possíveis edifícios'), ('carros', 'Possíveis carros'), ('outros', 'Outros')]:
        ax.plot(tempo, [r[campo] for r in det], label=label)
    ax.set(xlabel='Tempo no intervalo (s)', ylabel='Número de deteções', title=f'{pasta.name} — deteções por varrimento')
    ax.legend()
    ax.grid(alpha=.3)
    guardar(fig, saida, 'obstaculos.png')
    for campo, nome, ylabel in [('distancia_m', 'distancias.png', 'Distância ao base_link (m)'), ('velocidade_relativa_m_s', 'velocidades.png', 'Velocidade relativa aparente (m/s)')]:
        fig, ax = plt.subplots(figsize=(11, 5))
        for i, rows in grupos.items():
            # Pontos: não sugerir medições contínuas durante falhas de deteção.
            ax.plot([r['tempo_s'] for r in rows], [r[campo] for r in rows], '.', markersize=3, label=f'ID {i}')
        if ids and len(ids) <= 20:
            ax.legend(fontsize=7, ncol=max(1, (len(ids)+11)//12))
        elif not ids:
            ax.text(.5, .5, 'Nenhum veículo detetado', transform=ax.transAxes, ha='center')
        else:
            ax.text(.01, 1.01, 'Todos os IDs; legendas nas páginas de detalhe', transform=ax.transAxes, fontsize=8)
        ax.set(xlabel='Tempo no intervalo (s)', ylabel=ylabel, title=f'{pasta.name} — {ylabel}')
        ax.grid(alpha=.3)
        guardar(fig, saida, nome)
        if len(ids) > 20:
            for pagina, primeiro in enumerate(range(0, len(ids), 20), 1):
                fig, ax = plt.subplots(figsize=(12, 6))
                for i in ids[primeiro:primeiro+20]:
                    rows = grupos[i]
                    ax.plot([r['tempo_s'] for r in rows], [r[campo] for r in rows], '.', markersize=3, label=f'ID {i}')
                ax.set(xlabel='Tempo no intervalo (s)', ylabel=ylabel, title=f'{pasta.name} — detalhe {pagina}')
                ax.legend(fontsize=8, loc='center left', bbox_to_anchor=(1, .5))
                ax.grid(alpha=.3)
                guardar(fig, saida, f'{Path(nome).stem}_detalhe_{pagina:02d}.png')
    fig, ax = plt.subplots(figsize=(max(9, len(ids)*.4), 5))
    x = np.arange(len(ids))
    for offset, campo, label in [(-.2, 'comprimento_m', 'Comprimento'), (.2, 'largura_m', 'Largura')]:
        ax.bar(x + offset, [np.median([r[campo] for r in grupos[i]]) for i in ids], width=.4, label=label)
    ax.set_xticks(x, [f'ID {i}' for i in ids], rotation=45)
    ax.set(ylabel='Dimensão mediana (m)', title=f'{pasta.name} — dimensões aparentes por ID')
    if not ids:
        ax.text(.5, .5, 'Nenhum veículo detetado', transform=ax.transAxes, ha='center')
    ax.legend()
    guardar(fig, saida, 'dimensoes.png')
    with (saida / 'resumo.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['varrimentos', 'ids_distintos', 'media_carros_por_varrimento', 'processamento_medio_ms', 'processamento_p95_ms'])
        ms = [r['processamento_ms'] for r in det]
        writer.writerow([len(det), len(ids), np.mean([r['carros'] for r in det]), np.mean(ms), np.percentile(ms, 95)])
    print(f'Gráficos: {saida}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pasta', type=Path, help='Pasta de uma exportação ou de um único vídeo')
    args = parser.parse_args()
    pastas = [args.pasta] if (args.pasta / 'deteccoes.csv').exists() else sorted(p.parent for p in args.pasta.glob('*/deteccoes.csv'))
    if not pastas:
        parser.error('Não foram encontrados CSV de deteções nesta pasta.')
    for pasta in pastas:
        analisar(pasta)


if __name__ == '__main__':
    main()
