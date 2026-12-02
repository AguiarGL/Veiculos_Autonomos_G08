"""Representação de resultados já processados; não executa deteção."""
import numpy as np
from matplotlib.patches import Rectangle

CORES = {'muro': 'green', 'edificio': 'blue', 'carro': 'red', 'outro': 'darkorange'}


def desenhar(ax, resultado):
    ax.clear()
    p = np.asarray(resultado['pontos'])
    if p.size:
        ax.scatter(p[:, 0], p[:, 1], s=4, c='lightgray')
    for ob in resultado['objetos']:
        cor = CORES[ob['classe']]
        pontos = np.asarray(ob['pontos'])
        contorno = np.asarray(ob['contorno'])
        if pontos.size:
            ax.scatter(pontos[:, 0], pontos[:, 1], s=7, c=cor)
        if contorno.size:
            ax.plot(contorno[:, 0], contorno[:, 1], color=cor, linewidth=1.5)
    for tr in resultado['tracks']:
        hist = np.asarray(tr['trajetoria'])
        if len(hist) > 1:
            ax.plot(hist[:, 0], hist[:, 1], color='darkred', linewidth=1)
        v = tr['velocidade_relativa_m_s']
        texto = f"ID {tr['id']} | {tr['comprimento_m']:.2f} × {tr['largura_m']:.2f} m\nd={tr['distancia_m']:.2f} m | v aparente: " + ('indisponível' if v is None else f'{v:.2f} m/s')
        ax.annotate(texto, (tr['x_m'], tr['y_m']), xytext=(0, 18), textcoords='offset points', ha='center', color='darkred', fontsize=7, bbox=dict(facecolor='white', edgecolor='red', alpha=.85))
    ax.add_patch(Rectangle((-2.25, -.9), 4.5, 1.8, edgecolor='black', facecolor='gray', alpha=.3))
    ax.annotate('', xy=(3, 0), xytext=(0,0), arrowprops=dict(arrowstyle='->', color='black'))
    ax.text(0, 1.1, 'ATLASCAR2', ha='center', fontsize=9)
    ax.scatter([0,1.8575], [0,.76], c='black', s=15)
    for classe, cor in CORES.items():
        ax.plot([], [], c=cor, label={'muro':'Possíveis muros', 'edificio':'Possíveis edifícios', 'carro':'Possíveis carros', 'outro':'Outros'}[classe])
    c = resultado['contagens']
    ax.set(title=f"Varrimento {resultado['varrimento']} | t={resultado['tempo_s']:.2f} s\nMuros: {c['muros']} | Edifícios: {c['edificios']} | Carros: {c['carros']} | Outros: {c['outros']}", xlabel='X (m) — frente do carro', ylabel='Y (m) — esquerda do carro', xlim=(-22,22), ylim=(-22,22), aspect='equal')
    ax.legend(loc='upper left', fontsize=7)
    ax.grid(alpha=.4)
