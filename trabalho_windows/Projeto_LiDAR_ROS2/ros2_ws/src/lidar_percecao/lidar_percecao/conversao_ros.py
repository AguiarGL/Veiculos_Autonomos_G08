"""Conversão do contrato de resultados; sem deteção ou desenho."""
from geometry_msgs.msg import Point
from lidar_interfaces.msg import Resultado, Objeto, Track


def ponto(xy):
    p=Point(); p.x=float(xy[0]); p.y=float(xy[1]); p.z=0.
    return p


def para_ros(r):
    m=Resultado()
    m.header.frame_id=r['frame_id']
    m.header.stamp.sec=r['timestamp_ns']//10**9
    m.header.stamp.nanosec=r['timestamp_ns']%10**9
    for k in ['scan_frame_id','varrimento','tempo_s','processamento_ms','pontos_antes','pontos_depois','limiar_m']:
        setattr(m,k,r[k])
    for k,v in r['contagens'].items(): setattr(m,k,int(v))
    m.pontos=[ponto(p) for p in r['pontos']]
    for ob in r['objetos']:
        o=Objeto()
        for k in ['classe','id','comprimento_m','largura_m','distancia_m']: setattr(o,k,ob[k])
        o.centro=ponto(ob['centro']); o.pontos=[ponto(p) for p in ob['pontos']]; o.contorno=[ponto(p) for p in ob['contorno']]
        m.objetos.append(o)
    for tr in r['tracks']:
        t=Track()
        for k in ['id','x_m','y_m','comprimento_m','largura_m','distancia_m']: setattr(t,k,tr[k])
        t.velocidade_valida=tr['velocidade_relativa_m_s'] is not None
        t.velocidade_relativa_m_s=float(tr['velocidade_relativa_m_s'] or 0.)
        t.trajetoria=[ponto(p) for p in tr['trajetoria']]
        m.tracks.append(t)
    return m


def de_ros(m):
    r=dict(timestamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,frame_id=m.header.frame_id,contagens={k:getattr(m,k) for k in ['muros','edificios','carros','outros']},pontos=[[p.x,p.y] for p in m.pontos],objetos=[],tracks=[])
    for k in ['scan_frame_id','varrimento','tempo_s','processamento_ms','pontos_antes','pontos_depois','limiar_m']: r[k]=getattr(m,k)
    for o in m.objetos:
        ob={k:getattr(o,k) for k in ['classe','id','comprimento_m','largura_m','distancia_m']}
        ob.update(centro=[o.centro.x,o.centro.y],pontos=[[p.x,p.y] for p in o.pontos],contorno=[[p.x,p.y] for p in o.contorno])
        r['objetos'].append(ob)
    for t in m.tracks:
        tr={k:getattr(t,k) for k in ['id','x_m','y_m','comprimento_m','largura_m','distancia_m']}
        tr.update(velocidade_relativa_m_s=t.velocidade_relativa_m_s if t.velocidade_valida else None,trajetoria=[[p.x,p.y] for p in t.trajetoria])
        r['tracks'].append(tr)
    return r
