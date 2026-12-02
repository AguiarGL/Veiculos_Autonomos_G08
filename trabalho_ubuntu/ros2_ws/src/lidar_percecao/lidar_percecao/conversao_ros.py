"""Serialização ROS do resultado estruturado."""
from geometry_msgs.msg import Point
from lidar_interfaces.msg import Objeto, Resultado, Track


def ponto(xy):
    return Point(x=float(xy[0]), y=float(xy[1]), z=float(xy[2]) if len(xy) == 3 else 0.)


def para_ros(r):
    msg = Resultado()
    msg.header.frame_id = r['frame_id']
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(r['timestamp_ns'], 10**9)
    for k in ('scan_frame_id', 'sensor_frame_id', 'varrimento', 'tempo_s', 'processamento_ms',
              'pontos_antes', 'pontos_depois', 'pontos_sem_classe', 'limiar_m'):
        setattr(msg, k, r[k])
    msg.sensor_xyz = ponto(r['sensor_xyz'])
    for k, valor in r['contagens'].items():
        setattr(msg, k, int(valor))
    msg.pontos = [ponto(p) for p in r['pontos']]
    for obj in r['objetos']:
        msg.objetos.append(Objeto(
            **{k: obj[k] for k in ('classe', 'id', 'comprimento_m', 'largura_m', 'distancia_m', 'orientacao_rad')},
            centro=ponto(obj['centro']), pontos=[ponto(p) for p in obj['pontos']],
            contorno=[ponto(p) for p in obj['contorno']],
        ))
    for tr in r['tracks']:
        velocidade = tr['velocidade_relativa_m_s']
        msg.tracks.append(Track(
            **{k: tr[k] for k in ('id', 'x_m', 'y_m', 'comprimento_m', 'largura_m', 'distancia_m',
                                 'orientacao_rad', 'estado')},
            velocidade_valida=velocidade is not None,
            velocidade_relativa_m_s=velocidade if velocidade is not None else float('nan'),
            trajetoria=[ponto(p) for p in tr['trajetoria']],
        ))
    return msg
