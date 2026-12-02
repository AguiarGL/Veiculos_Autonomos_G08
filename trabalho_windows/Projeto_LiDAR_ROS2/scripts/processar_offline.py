"""Aplicação 1: rosbag -> perceção -> JSONL e CSV. Sem renderização."""
from pathlib import Path
import argparse
import csv
import json
import sys
import math
import numpy as np
from rosbags.highlevel import AnyReader

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ/'ros2_ws/src/lidar_percecao'))
from lidar_percecao.core import Percecao
from recortar_dados import INTERVALOS


def transformacao(reader):
    for c,t,b in reader.messages(connections=[c for c in reader.connections if c.topic == '/tf_static']):
        for tr in reader.deserialize(b,c.msgtype).transforms:
            if tr.header.frame_id == 'base_link' and tr.child_frame_id == 'left_laser':
                q=tr.transform.rotation
                if abs(q.x)>1e-8 or abs(q.y)>1e-8:
                    raise ValueError('Esta implementação 2D exige roll e pitch nulos')
                yaw=2*math.atan2(q.z,q.w)
                v=tr.transform.translation
                return np.array([[math.cos(yaw),-math.sin(yaw),0,v.x],[math.sin(yaw),math.cos(yaw),0,v.y],[0,0,1,v.z],[0,0,0,1]])
    raise ValueError('Transformação base_link -> left_laser não encontrada no bag')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dados', type=Path, default=RAIZ/'dados')
    parser.add_argument('--saida', type=Path, required=True)
    parser.add_argument('--limiar', type=float, default=.18)
    parser.add_argument('--intervalo', choices=['todos',*INTERVALOS],default='todos')
    args=parser.parse_args()
    args.saida.mkdir(parents=True,exist_ok=True)
    for nome,inicio in INTERVALOS.items():
        if args.intervalo not in ('todos',nome): continue
        pasta=args.saida/nome
        pasta.mkdir()
        with AnyReader([args.dados/nome]) as reader:
            matriz=transformacao(reader)
            motor=Percecao(args.limiar,matriz)
            cs=[c for c in reader.connections if c.topic=='/left_laser/laserscan']
            with (pasta/'resultados.jsonl').open('w',encoding='utf-8') as fj, (pasta/'deteccoes.csv').open('w',encoding='utf-8',newline='') as fd, (pasta/'tracking.csv').open('w',encoding='utf-8',newline='') as ft:
                wd=csv.DictWriter(fd,fieldnames=['timestamp_ns','tempo_s','varrimento','muros','edificios','carros','outros','processamento_ms','pontos_antes','pontos_depois'])
                wt=csv.DictWriter(ft,fieldnames=['timestamp_ns','tempo_s','varrimento','id','x_m','y_m','comprimento_m','largura_m','distancia_m','velocidade_relativa_m_s'])
                wd.writeheader(); wt.writeheader()
                for c,t,b in reader.messages(connections=cs,start=inicio,stop=inicio+20*10**9):
                    scan=reader.deserialize(b,c.msgtype)
                    stamp=scan.header.stamp.sec*10**9+scan.header.stamp.nanosec
                    result=motor.processar(scan,stamp,(t-inicio)/1e9)
                    result['bag_timestamp_ns']=t
                    fj.write(json.dumps(result,ensure_ascii=False,allow_nan=False)+'\n')
                    base=dict(timestamp_ns=stamp,tempo_s=result['tempo_s'],varrimento=result['varrimento'])
                    wd.writerow(dict(base,**result['contagens'],processamento_ms=result['processamento_ms'],pontos_antes=result['pontos_antes'],pontos_depois=result['pontos_depois']))
                    for tr in result['tracks']:
                        wt.writerow(dict(base,**{k:v for k,v in tr.items() if k!='trajetoria'}))
                    if motor.numero%100==0: print(f'{nome}: {motor.numero} scans ({result["tempo_s"]:.2f} s)',flush=True)
            if motor.numero==0: raise ValueError('Sem scans')
            (pasta/'metadados.json').write_text(json.dumps(dict(inicio_ns=inicio,duracao_s=20,scans=motor.numero,limiar_m=args.limiar,matriz_sensor_para_base_link=matriz.tolist(),referencial='base_link',relogio_tracking='header.stamp do LaserScan',intervalo_selecionado_por='timestamp de gravação do rosbag',velocidade='relativa aparente, sem compensação do movimento do carro',estado='processamento offline; execução ROS deve ser validada no ambiente Ubuntu'),ensure_ascii=False,indent=2),encoding='utf-8')
        print(f'Concluído: {pasta}',flush=True)


if __name__=='__main__': main()
