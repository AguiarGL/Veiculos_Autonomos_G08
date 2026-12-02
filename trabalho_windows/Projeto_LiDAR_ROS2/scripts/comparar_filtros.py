"""Mesmo scan, transformação corrigida e três intensidades de filtragem."""
from pathlib import Path
import json
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
RAIZ=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(RAIZ/'ros2_ws/src/lidar_percecao'))
from lidar_percecao.core import Percecao
from lidar_percecao.render import desenhar
from processar_offline import transformacao


def main():
    pasta=RAIZ/'resultados/comparacao_filtros'
    pasta.mkdir(exist_ok=True)
    target=1796049956620463982
    with AnyReader([RAIZ/'dados/video_2']) as reader:
        matriz=transformacao(reader)
        c,t,b=next(reader.messages(connections=[c for c in reader.connections if c.topic=='/left_laser/laserscan'],start=target,stop=target+1))
        scan=reader.deserialize(b,c.msgtype)
        stamp=scan.header.stamp.sec*10**9+scan.header.stamp.nanosec
    fig,axes=plt.subplots(1,3,figsize=(21,8.5))
    resumo=[]
    for ax,limiar in zip(axes,[0.,.20,.18]):
        result=Percecao(limiar,matriz).processar(scan,stamp,(t-1796049942363000000)/1e9)
        desenhar(ax,result)
        ax.set_title(('Sem filtro de vizinhança' if limiar==0 else f'Filtro de vizinhança: {limiar:.2f} m')+f"\nMuros: {result['contagens']['muros']} | Carros: {result['contagens']['carros']}\nPontos: {result['pontos_depois']}/{result['pontos_antes']}")
        resumo.append(dict(limiar_m=limiar,contagens=result['contagens'],pontos_antes=result['pontos_antes'],pontos_depois=result['pontos_depois']))
    fig.suptitle('Mesmo varrimento real — sem filtro, filtro anterior e filtro reforçado\nReferencial base_link corrigido a partir de /tf_static',fontsize=15)
    fig.text(.5,.025,'A remoção de pontos também pode alterar a segmentação e introduzir falhas. Mais filtragem não garante melhores deteções.',ha='center',fontsize=11)
    fig.tight_layout(rect=(0,.10,1,.90))
    fig.savefig(pasta/'comparacao_filtros.png',dpi=180)
    fig.savefig(pasta/'comparacao_filtros.svg')
    (pasta/'metadados.json').write_text(json.dumps(dict(bag_timestamp_ns=t,scan_timestamp_ns=stamp,resultados=resumo),ensure_ascii=False,indent=2),encoding='utf-8')
    plt.close(fig)
    print(pasta)


if __name__=='__main__': main()
