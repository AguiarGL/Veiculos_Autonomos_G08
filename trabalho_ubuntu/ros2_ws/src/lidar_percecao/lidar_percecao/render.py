"""Vista 2D offline a partir do contrato de resultados."""
from datetime import datetime, timezone

from matplotlib.collections import LineCollection
from matplotlib.patches import Rectangle
import numpy as np

CLASSES = {
    'muro': ('#208348', 'Possíveis muros'),
    'edificio': ('#2a61c8', 'Possíveis edifícios'),
    'carro': ('#bc2138', 'Possíveis carros'),
    'outro': ('#c26a15', 'Outros obstáculos'),
}


class Vista:
    def __init__(self, fig, nome):
        self.fig = fig
        self.ax = fig.add_axes((.095, .125, .85, .72))
        ax = self.ax
        fig.set_facecolor('#f4f6f7')
        ax.set_facecolor('white')
        fig.text(.075, .94, 'ATLASCAR2  |  PERCEÇÃO LiDAR 2D', fontsize=17, weight='bold', color='#192632')
        self.tempo = fig.text(.075, .893, '', fontsize=9, color='#334654')
        fig.text(.925, .94, nome.replace('_', ' ').upper(), fontsize=10, ha='right', color='#334654')
        self.resumo = fig.text(.925, .893, '', fontsize=9, ha='right', color='#334654')
        self.bruto = ax.scatter([], [], s=5, c='#9ca5ae', label='Pontos sem classe', zorder=2)
        self.classes = {}
        self.contornos = {}
        for classe, (cor, rotulo) in CLASSES.items():
            self.classes[classe] = ax.scatter([], [], s=9, c=cor, label=rotulo, zorder=3)
            linhas = LineCollection([], colors=cor, linewidths=1.35, zorder=4)
            ax.add_collection(linhas)
            self.contornos[classe] = linhas
        self.trajectorias = LineCollection([], colors='#9b2147', linewidths=1.05, linestyles='dashed', zorder=4)
        ax.add_collection(self.trajectorias)
        ax.add_patch(Rectangle((-2.25, -.9), 4.5, 1.8, edgecolor='#2a3841',
                               facecolor='#d9e0e4', zorder=5))
        ax.annotate('', xy=(3.15, 0), xytext=(0., 0.),
                    arrowprops=dict(arrowstyle='->', color='#273841', lw=1.5), zorder=6)
        ax.text(0, 1.05, 'ATLASCAR2', ha='center', color='#263745', fontsize=8, zorder=6)
        self.sensor = ax.scatter([], [], c='#182b3a', marker='D', s=28, label='LiDAR direito', zorder=7)
        self.rotulos = []
        ax.set(xlabel='X (m) · sentido da marcha', ylabel='Y (m) · esquerda do veículo',
               xlim=(-22, 23), ylim=(-23, 21), aspect='equal')
        ax.grid(color='#e4eaee', zorder=0)
        ax.tick_params(labelsize=8, colors='#4d5e69')
        for s in ax.spines.values():
            s.set_color('#ced7dd')
        fig.legend(loc='lower center', bbox_to_anchor=(.5, .012), ncols=3, fontsize=8, frameon=False)

    def desenhar(self, resultado):
        for rotulo in self.rotulos:
            rotulo.remove()
        self.rotulos.clear()
        self.bruto.set_offsets(np.asarray(resultado['pontos']).reshape(-1, 2))
        self.sensor.set_offsets([resultado['sensor_xyz'][:2]])
        for classe in CLASSES:
            objetos = [o for o in resultado['objetos'] if o['classe'] == classe]
            pontos = [p for obj in objetos for p in obj['pontos']]
            self.classes[classe].set_offsets(np.array(pontos).reshape(-1, 2))
            self.contornos[classe].set_segments([obj['contorno'] for obj in objetos])
        self.trajectorias.set_segments([tr['trajetoria'] for tr in resultado['tracks'] if len(tr['trajetoria']) > 1])
        ocupados = []
        for tr in resultado['tracks']:
            v = tr['velocidade_relativa_m_s']
            velocidade = 'indisponível' if v is None else f'{v:.2f} m/s'
            texto = (f"Carro ID {tr['id']}\n{tr['comprimento_m']:.2f} × {tr['largura_m']:.2f} m\n"
                     f"d = {tr['distancia_m']:.2f} m\nv rel. aparente = {velocidade}")
            xy = np.array([tr['x_m'], tr['y_m']])
            candidatos = ([4, 4], [-4, 4], [4, -4], [-4, -4], [0, 7], [0, -7])
            posicoes = [np.clip(xy + d, [-16, -18], [17, 15]) for d in candidatos]
            pos = next((p for p in posicoes if all(abs(p[0]-o[0]) > 9 or abs(p[1]-o[1]) > 5
                                                   for o in ocupados)), posicoes[0])
            ocupados.append(pos)
            self.rotulos.append(self.ax.annotate(
                texto, xy, xytext=pos, ha='center', va='center', color='#872139', fontsize=7.1,
                arrowprops=dict(arrowstyle='-', linewidth=.6, color='#a73f50'),
                bbox=dict(boxstyle='round,pad=.35', facecolor='white', edgecolor='#cf9aa6', alpha=.96),
                zorder=8,
            ))
        c = resultado['contagens']
        self.resumo.set_text(f"Muros {c['muros']}  ·  Edifícios {c['edificios']}  ·  Carros {c['carros']}  ·  Outros {c['outros']}")
        segundos, ns = divmod(resultado['timestamp_ns'], 10**9)
        instante = datetime.fromtimestamp(segundos, timezone.utc).strftime('%d/%m/%Y %H:%M:%S')
        indice = resultado.get('varrimento_global', resultado['varrimento'])
        self.tempo.set_text(f"{instante}.{ns//1000000:03d} UTC  ·  t = {resultado['tempo_s']:.2f} s  ·  Scan {indice}")
