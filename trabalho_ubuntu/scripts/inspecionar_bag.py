"""Audita a gravação através da API rosbag2 e desserialização ROS Jazzy."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from statistics import median

import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def inspecionar(uri, topico):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    meta = reader.get_metadata()
    contagens = {t.topic_metadata.name: t.message_count for t in meta.topics_with_message_count}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topico, '/tf_static', '/tf']))
    stamps, tempos_bag, estaticas = [], [], []
    formas = set()
    exemplo = None
    while reader.has_next():
        topic, payload, momento = reader.read_next()
        if topic == topico:
            scan = deserialize_message(payload, LaserScan)
            stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
            stamps.append(stamp)
            tempos_bag.append(momento)
            formas.add((scan.header.frame_id, len(scan.ranges), len(scan.intensities),
                        scan.angle_min, scan.angle_max, scan.angle_increment, scan.range_max, scan.scan_time))
            if len(stamps) == 1:
                exemplo = {'registro_ns': momento, 'header_ns': stamp, 'range_min_m': scan.range_min,
                           'time_increment_s': scan.time_increment}
        elif topic == '/tf_static':
            for tf in deserialize_message(payload, TFMessage).transforms:
                t, q = tf.transform.translation, tf.transform.rotation
                estaticas.append({'parent': tf.header.frame_id, 'child': tf.child_frame_id,
                                  'xyz_m': [t.x, t.y, t.z], 'quat_xyzw': [q.x, q.y, q.z, q.w],
                                  'yaw_deg': math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),
                                                                     1-2*(q.y*q.y+q.z*q.z)))})
    if not stamps:
        raise ValueError(f'Tópico sem varrimentos: {topico}')
    scans = [dict(frame=f, raios=r, intensidades=i, angulo_inicial_deg=math.degrees(a),
                  angulo_final_deg=math.degrees(b), campo_deg=math.degrees(b-a),
                  resolucao_deg=math.degrees(d), range_max_m=m, scan_time_s=p)
             for f, r, i, a, b, d, m, p in sorted(formas)]
    deltas = [b-a for a, b in zip(stamps, stamps[1:])]
    return dict(contagens=contagens, duracao_ns=meta.duration.nanoseconds,
                primeiro_registo_scan_ns=tempos_bag[0], ultimo_registo_scan_ns=tempos_bag[-1],
                media_hz=(len(stamps)-1)*1e9/(stamps[-1]-stamps[0]),
                mediana_intervalo_header_ms=median(deltas)/1e6,
                headers_repetidos=sum(d == 0 for d in deltas), headers_atras=sum(d < 0 for d in deltas),
                maior_intervalo_header_ms=max(deltas)/1e6,
                maior_diferenca_header_registo_ms=max(abs(a-b) for a,b in zip(stamps,tempos_bag))/1e6,
                configuracoes_scan=scans, primeiro_scan=exemplo, tf_static=estaticas,
                primeiro_header_utc=datetime.fromtimestamp(stamps[0]/1e9, timezone.utc).isoformat())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--topico', default='/left_laser/laserscan')
    args = parser.parse_args()
    print(json.dumps(inspecionar(args.bag, args.topico), indent=2))
