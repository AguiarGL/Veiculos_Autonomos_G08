"""Gera MP4 em tempo de reprodução arbitrário a partir de resultados.jsonl."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / 'ros2_ws/src/lidar_percecao'))
from lidar_percecao.render import Vista


def exportar(pasta, velocidade, fps_dados, largura, altura, nome):
    meta = json.loads((pasta / 'metadados.json').read_text())
    duracao = meta['duracao_dados_s']
    total = max(1, round(duracao * fps_dados))
    nome = nome or pasta.name + '.mp4'
    if Path(nome).name != nome or Path(nome).suffix.lower() != '.mp4':
        raise ValueError('Indica um nome de ficheiro com extensão .mp4')
    destino = pasta / nome
    if destino.exists():
        raise FileExistsError(destino)
    nome_img = 'frame' if nome == pasta.name + '.mp4' else destino.stem + '_frame'
    with TemporaryDirectory(prefix=f'.{destino.stem}.', dir=pasta) as temporaria:
        pasta_temp = Path(temporaria)
        parcial = pasta_temp / nome
        pos = codificar(pasta, parcial, nome_img, velocidade, fps_dados, largura, altura, total)
        os.link(parcial, destino)
        for imagem in pasta_temp.glob(f'{nome_img}_*.png'):
            imagem.replace(pasta / imagem.name)
    (pasta / f'{destino.stem}_video.json').write_text(json.dumps({
        'frames': pos, 'fps': fps_dados * velocidade, 'velocidade_reproducao': velocidade,
        'duracao_video_s': pos / (fps_dados * velocidade), 'largura': largura, 'altura': altura,
    }, indent=2) + '\n')
    print(f'{destino}: {pos} frames, {pos / (fps_dados * velocidade):.2f} s', flush=True)


def codificar(pasta, parcial, nome_img, velocidade, fps_dados, largura, altura, total):
    dpi = 100
    fig = plt.figure(figsize=(largura/dpi, altura/dpi), dpi=dpi)
    vista = Vista(fig, pasta.name)
    cmd = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin', '-y', '-f', 'rawvideo',
           '-pixel_format', 'rgba', '-video_size', f'{largura}x{altura}',
           '-framerate', str(fps_dados * velocidade), '-i', '-', '-an',
           '-c:v', 'libx264', '-preset', 'fast', '-crf', '20', '-threads', '3',
           '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(parcial)]
    pos = 0
    anterior = None
    desenhado = None
    try:
        with (pasta / 'resultados.jsonl').open(encoding='utf-8') as f, subprocess.Popen(cmd, stdin=subprocess.PIPE) as video:
            def frame(r):
                nonlocal desenhado, pos
                if r is not desenhado:
                    vista.desenhar(r)
                    fig.canvas.draw()
                    desenhado = r
                video.stdin.write(fig.canvas.buffer_rgba().cast('B'))
                if pos in (0, total // 2):
                    fig.savefig(parcial.parent / f'{nome_img}_{pos:04d}.png', dpi=dpi)
                pos += 1

            for linha in f:
                atual = json.loads(linha)
                while pos < total and pos / fps_dados < atual['tempo_s']:
                    frame(anterior or atual)
                anterior = atual
                if pos == total:
                    break
            if anterior is None:
                raise ValueError('Resultados vazios')
            while pos < total:
                frame(anterior)
            video.stdin.close()
            if video.wait():
                raise RuntimeError('FFmpeg não conseguiu finalizar o vídeo')
    finally:
        plt.close(fig)
    return pos


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pasta', type=Path)
    parser.add_argument('--fps-dados', type=float, default=50.)
    parser.add_argument('--velocidade', type=float, default=.5)
    parser.add_argument('--resolucao', default='1200x900')
    parser.add_argument('--nome')
    args = parser.parse_args()
    try:
        largura, altura = map(int, args.resolucao.lower().split('x'))
    except ValueError:
        parser.error('Resolução esperada no formato 1200x900')
    if not (0 < args.fps_dados <= 100 and 0 < args.velocidade <= 10
            and min(largura, altura) >= 320 and largura % 2 == altura % 2 == 0):
        parser.error('FPS, velocidade ou resolução inválidos')
    pastas = [args.pasta] if (args.pasta / 'resultados.jsonl').exists() else sorted(
        p.parent for p in args.pasta.glob('*/resultados.jsonl'))
    if not pastas or (args.nome and len(pastas) != 1):
        parser.error('Sem resultados ou nome personalizado aplicado a vários intervalos')
    for pasta in pastas:
        exportar(pasta, args.velocidade, args.fps_dados, largura, altura, args.nome)


if __name__ == '__main__':
    main()
