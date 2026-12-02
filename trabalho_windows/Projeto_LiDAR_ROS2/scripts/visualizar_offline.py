"""Aplicação 2: lê apenas resultados.jsonl e produz MP4 e imagens."""
from pathlib import Path
import argparse
import json
import sys
import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

RAIZ=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(RAIZ/'ros2_ws/src/lidar_percecao'))
from lidar_percecao.render import desenhar


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pasta',type=Path)
    parser.add_argument('--fps',type=float,default=50/3,help='Cadência visual no tempo dos dados; todos os scans ficam no JSONL/CSV')
    parser.add_argument('--velocidade',type=float,default=.5)
    args=parser.parse_args()
    if not 0<args.fps<=100 or not 0<args.velocidade<=10: parser.error('FPS/velocidade inválidos')
    pastas=[args.pasta] if (args.pasta/'resultados.jsonl').exists() else sorted(p.parent for p in args.pasta.glob('*/resultados.jsonl'))
    if not pastas: parser.error('Sem resultados.jsonl')
    for pasta in pastas:
        video_path=pasta/f'{pasta.name}.mp4'
        if video_path.exists(): raise FileExistsError(f'Preservar o vídeo existente: {video_path}')
        fig,ax=plt.subplots(figsize=(12,9),dpi=100)
        video=cv2.VideoWriter(str(video_path),cv2.VideoWriter_fourcc(*'mp4v'),args.fps*args.velocidade,(1200,900))
        if not video.isOpened(): raise RuntimeError('Falha no gravador')
        target=0
        anterior=None
        alvo_frames=round(20*args.fps)
        comparativo=None
        try:
            with (pasta/'resultados.jsonl').open(encoding='utf-8') as f:
                for line in f:
                    atual=json.loads(line)
                    while target<alvo_frames and target/args.fps<atual['tempo_s']:
                        escolhido=anterior if anterior is not None else atual
                        desenhar(ax,escolhido)
                        fig.tight_layout()
                        fig.canvas.draw()
                        video.write(cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba()),cv2.COLOR_RGBA2BGR))
                        if target in (0,round(alvo_frames/2)):
                            fig.savefig(pasta/f'frame_{target:04d}.png',dpi=180)
                        target+=1
                    anterior=atual
            if anterior is None: raise ValueError('JSONL vazio')
            while target<alvo_frames:
                desenhar(ax,anterior); fig.tight_layout(); fig.canvas.draw()
                video.write(cv2.cvtColor(np.asarray(fig.canvas.buffer_rgba()),cv2.COLOR_RGBA2BGR)); target+=1
        finally:
            video.release(); plt.close(fig)
        print(f'Vídeo: {video_path} ({target} frames)',flush=True)


if __name__=='__main__': main()
