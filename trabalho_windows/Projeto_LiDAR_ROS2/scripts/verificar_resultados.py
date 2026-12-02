"""Verificar recortes, integridade dos resultados, CSV e descodificação MP4."""
from pathlib import Path
import argparse
import csv
import hashlib
import json
from collections import Counter
import cv2
from rosbags.highlevel import AnyReader


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pasta',type=Path)
    args=parser.parse_args()
    raiz=Path(__file__).resolve().parents[1]
    relatorios={}
    for nome in ['video_1','video_2']:
        pasta=args.pasta/nome
        proveniencia=json.loads((raiz/'dados'/f'{nome}_proveniencia.json').read_text(encoding='utf-8'))
        with AnyReader([raiz/'dados'/nome]) as reader:
            cs=[c for c in reader.connections if c.topic=='/left_laser/laserscan']
            stamps=[]; digest=hashlib.sha256()
            for c,t,b in reader.messages(connections=cs):
                assert proveniencia['inicio_ns']<=t<proveniencia['fim_exclusivo_ns']
                digest.update(b)
                scan=reader.deserialize(b,c.msgtype)
                stamps.append(scan.header.stamp.sec*10**9+scan.header.stamp.nanosec)
            assert digest.hexdigest()==proveniencia['sha256_payloads_laserscan']
        resultados=[json.loads(line) for line in (pasta/'resultados.jsonl').open(encoding='utf-8')]
        det=list(csv.DictReader((pasta/'deteccoes.csv').open(encoding='utf-8')))
        tr=list(csv.DictReader((pasta/'tracking.csv').open(encoding='utf-8')))
        assert len(resultados)==len(det)==len(stamps)==proveniencia['scans']
        assert [r['timestamp_ns'] for r in resultados]==stamps
        assert len(tr)==sum(r['contagens']['carros'] for r in resultados)
        for r,d in zip(resultados,det):
            assert r['frame_id']=='base_link' and r['scan_frame_id']=='left_laser'
            assert r['pontos_depois']<=r['pontos_antes']
            assert len(r['pontos'])==r['pontos_depois']
            assert len(r['tracks'])==r['contagens']['carros']
            assert len({t['id'] for t in r['tracks']})==len(r['tracks'])
            classes=Counter(o['classe'] for o in r['objetos'])
            for campo,classe in [('muros','muro'),('carros','carro'),('edificios','edificio'),('outros','outro')]:
                assert r['contagens'][campo]==int(d[campo])==classes[classe]
        v=cv2.VideoCapture(str(pasta/f'{nome}.mp4'))
        fps=v.get(cv2.CAP_PROP_FPS); previsto=int(v.get(cv2.CAP_PROP_FRAME_COUNT)); n=0
        while True:
            ok,_=v.read()
            if not ok: break
            n+=1
        v.release()
        assert n==previsto>0 and abs(n/fps-40)<.15
        for nome_grafico in ['obstaculos.png','distancias.png','dimensoes.png','velocidades.png']:
            assert (pasta/'graficos'/nome_grafico).stat().st_size>1000
        relatorios[nome]=dict(estado='aprovado_offline',scans=len(stamps),observacoes_tracking=len(tr),scans_sem_carros=sum(r['contagens']['carros']==0 for r in resultados),frames_mp4=n,fps=fps,duracao_video_s=n/fps,hash_payloads_recorte='confere',contagens_objetos_csv='conferem',ros='não executado neste Windows')
    (args.pasta/'verificacao_offline.json').write_text(json.dumps(relatorios,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(relatorios,ensure_ascii=False,indent=2))


if __name__=='__main__': main()
